#include "MaxNavObstacles.h"
#include "Components/ShapeComponent.h"
#include "Components/SphereComponent.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "NavModifierComponent.h"
#include "MaxNavProjectSettings.h"
#include "NavAreas/NavArea_Null.h"
#include "NavAreas/NavArea_Obstacle.h"

#include "MaxNavigationData.h"
#include "NavigationOctree.h"
#include "NavigationSystem.h"

FMaxNavAreas* FMaxNavAreas::Get(UWorld* World, int32 AgentIndex)
{
	auto* Nav = FNavigationSystem::GetCurrent<UNavigationSystemV1>(World);
	if (!Nav)
	{
		return nullptr;
	}
	auto* Owner = Cast<AMaxNavigationData>(Nav->GetSupportedAgents().IsValidIndex(AgentIndex)
	                                           ? Nav->GetNavDataForProps(Nav->GetSupportedAgents()[AgentIndex])
	                                           : Nav->GetDefaultNavDataInstance(FNavigationSystem::DontCreate));
	return Owner ? &Owner->Areas : nullptr;
}

void FMaxNavAreas::Block(AActor* Owner, FVector Center, float Radius)
{
	if (!IsValid(Owner) || (!Data.IsValid() || Owner->GetWorld() != Data->GetWorld()) || !FMath::IsFinite(Radius) || Radius <= 0 || Center.ContainsNaN())
	{
		return;
	}
	auto* Shape = NewObject<USphereComponent>(Owner, NAME_None, RF_Transient);
	Shape->InitSphereRadius(Radius);
	Shape->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	Shape->SetGenerateOverlapEvents(false);
	Shape->SetWorldLocation(Center);
	Shape->bDynamicObstacle = true;
	Shape->SetAreaClassOverride(UNavArea_Null::StaticClass());
	Shape->SetCanEverAffectNavigation(true);
	Shape->RegisterComponent();
	Created.Add(Shape);
	RegisterShape(Shape);
}

void FMaxNavAreas::Release(AActor* Owner)
{
	for (int32 I = Created.Num() - 1; I >= 0; --I)
	{
		auto* Shape = Created[I].Get();
		if (!Shape || Shape->GetOwner() == Owner)
		{
			if (Shape)
			{
				Shape->DestroyComponent();
			}
			Created.RemoveAtSwap(I);
			Immediate.Remove(Shape);
		}
	}
	if (auto* Nav = Data.Get())
	{
		Nav->RefreshGraph();
	}
}

void FMaxNavAreas::RegisterShape(UShapeComponent* Shape)
{
	Immediate.AddUnique(Shape);
	if (auto* Nav = Data.Get())
	{
		Nav->RefreshGraph();
	}
}

void FMaxNavAreas::Refresh(AMaxNavigationData& Owner)
{
	Data = &Owner;
	FMaxAreaMask Next;
	Next.Radius = Owner.GetConfig().AgentRadius;
	Next.Lift = GetDefault<UMaxNavProjectSettings>()->ProbeHeight;
	auto Add = [&](const FBox& Bounds, UClass* Type, double Radius = 0.)
	{
		if (!Bounds.IsValid || !Type || !Type->IsChildOf(UNavArea::StaticClass()))
		{
			return;
		}
		auto* Area = Type->GetDefaultObject<UNavArea>();
		const bool bHard = Type->IsChildOf(UNavArea_Null::StaticClass());
		if (bHard || Area->DefaultCost > 1.f || Area->GetFixedAreaEnteringCost() > 0.f)
		{
			Next.Regions.Add({Bounds, Radius * Radius, FMath::Max(0.f, Area->DefaultCost - 1.f),
			                  FMath::Max(0.f, Area->GetFixedAreaEnteringCost()), bHard});
		}
	};
	// Same-frame exclusions precede the deferred octree update. Avoid counting an obstacle twice.
	Immediate.RemoveAllSwap([](const auto& Weak)
	                        { return !Weak.IsValid() || !Weak->IsRegistered(); });
	for (const auto& Weak : Immediate)
	{
		const auto* Shape = Weak.Get();
		if (Shape->CanEverAffectNavigation() && Shape->bDynamicObstacle)
		{
			const auto* Sphere = Cast<USphereComponent>(Shape);
			Add(Shape->Bounds.GetBox(), Shape->GetDesiredAreaClass().Get(), Sphere ? Sphere->GetScaledSphereRadius() : 0.);
		}
	}
	if (auto* Nav = FNavigationSystem::GetCurrent<UNavigationSystemV1>(Owner.GetWorld()))
	{
		FNavigationOctreeFilter Filter;
		Filter.bIncludeAreas = true;
		TArray<FNavigationOctreeElement> Elements;
		FBox Bounds(ForceInit);
		if (const auto* Graph = UMaxNavigationSourceData::Find(Owner.GetWorld()))
		{
			if (Graph->bIncludeStreamingLevels)
			{
				// One Octree can contain modifiers from several independently loaded levels.
				Bounds = FBox(FVector(-HALF_WORLD_MAX), FVector(HALF_WORLD_MAX));
			}
			for (const auto& P : Graph->NavigationPoints)
			{
				if (P)
				{
					Bounds += P->Location;
				}
			}
		}
		if (Bounds.IsValid && Nav->GetNavOctree())
		{
			Nav->FindElementsInNavOctree(Bounds.ExpandBy(1500.), Filter, Elements);
		}
		for (const auto& Element : Elements)
		{
			const auto* Shape = Cast<UShapeComponent>(Element.GetSourceElement()->GetWeakUObject().Get());
			if (Shape && (!Shape->IsRegistered() || Immediate.ContainsByPredicate([Shape](const auto& W)
			                                                                      { return W.Get() == Shape; })))
			{
				continue;
			}
			const auto Modifiers = Element.GetModifierForAgent(&Owner.GetConfig());
			for (const auto& Modifier : Modifiers.GetAreas())
			{
				Add(Modifier.GetBounds(), Modifier.GetAreaClass().Get());
			}
		}
	}
	if (Next.Regions != Mask.Regions)
	{
		++Serial;
	}
	Mask = MoveTemp(Next);
}

void FMaxNavAreas::ForEachArea(TFunctionRef<void(const FBox&, bool)> Visitor) const
{
	for (const auto& Area : Mask.Regions)
	{
		Visitor(Area.Bounds, Area.bHard);
	}
}

bool FMaxNavAreas::Test(FVector A, FVector B, bool bLeaving, double* Penalty) const
{
	return Mask.Test(A, B, bLeaving, Penalty);
}

bool FMaxAreaMask::Test(FVector A, FVector B, bool bLeaving, double* Penalty) const
{
	A.Z += Lift;
	B.Z += Lift;
	for (const auto& Area : Regions)
	{
		const bool Sphere = Area.RadiusSquared > 0.;
		const FVector Origin = Area.Bounds.GetCenter();
		const FBox Box = Area.Bounds.ExpandBy(FVector(Radius, Radius, 0.));
		const bool Inside = Sphere ? FVector::DistSquared(A, Origin) < Area.RadiusSquared : Box.IsInsideOrOn(A);
		const bool EndsInside = Sphere ? FVector::DistSquared(B, Origin) < Area.RadiusSquared : Box.IsInsideOrOn(B);
		if (!Inside && !EndsInside && !(Sphere ? FMath::PointDistToSegmentSquared(Origin, A, B) < Area.RadiusSquared : FMath::LineBoxIntersection(Box, A, B, B - A)))
		{
			continue;
		}
		if (Area.bHard)
		{
			if (bLeaving && Inside && !EndsInside && FVector::DotProduct(A - Origin, B - A) >= 0.)
			{
				continue;
			}
			return true;
		}
		if (Penalty)
		{
			*Penalty += FVector::Distance(A, B) * Area.Cost + Area.Entry;
		}
	}
	return false;
}
