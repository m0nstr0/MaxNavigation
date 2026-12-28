#include "MaxNavObstacles.h"
#include "Components/ShapeComponent.h"
#include "Components/SphereComponent.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "NavModifierComponent.h"
#include "MaxNavProjectSettings.h"
#include "NavAreas/NavArea_Null.h"
#include "NavAreas/NavArea_Obstacle.h"

TStatId UMaxNavObstacleSubsystem::GetStatId() const
{
	RETURN_QUICK_DECLARE_CYCLE_STAT(UMaxNavObstacleSubsystem, STATGROUP_Tickables);
}

void UMaxNavObstacleSubsystem::Block(AActor* Owner, FVector Center, float Radius)
{
	if (!IsValid(Owner) || Owner->GetWorld() != GetWorld() || !FMath::IsFinite(Radius) || Radius <= 0 || Center.ContainsNaN())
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

void UMaxNavObstacleSubsystem::Release(AActor* Owner)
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
			++Serial;
		}
	}
}

void UMaxNavObstacleSubsystem::Observe(AActor* Actor)
{
	if (IsValid(Actor))
	{
		TInlineComponentArray<UNavModifierComponent*> Sources(Actor);
		for (auto* Source : Sources)
		{
			if (Source && !Modifiers.ContainsByPredicate([Source](const FModifier& M)
			                                             { return M.Source.Get() == Source; }))
			{
				Modifiers.Add({Source, Source->GetNavigationBounds(), Source->AreaClass.Get()});
				++Serial;
			}
		}
		TInlineComponentArray<UShapeComponent*> Shapes(Actor);
		for (auto* Shape : Shapes)
		{
			RegisterShape(Shape);
		}
	}
}

void UMaxNavObstacleSubsystem::OnWorldBeginPlay(UWorld& World)
{
	Super::OnWorldBeginPlay(World);
	for (TActorIterator<AActor> It(&World); It; ++It)
	{
		Observe(*It);
	}
	SpawnHandle = World.AddOnActorSpawnedHandler(FOnActorSpawned::FDelegate::CreateUObject(this, &UMaxNavObstacleSubsystem::Observe));
}

void UMaxNavObstacleSubsystem::Deinitialize()
{
	if (auto* World = GetWorld())
	{
		World->RemoveOnActorSpawnedHandler(SpawnHandle);
	}
	Entries.Reset();
	Modifiers.Reset();
	Created.Reset();
	Super::Deinitialize();
}

void UMaxNavObstacleSubsystem::RegisterShape(UShapeComponent* Shape)
{
	if (!IsValid(Shape) || !Shape->bDynamicObstacle || !Shape->CanEverAffectNavigation() ||
	    Entries.ContainsByPredicate([Shape](const FEntry& Entry)
	                                { return Entry.Shape.Get() == Shape; }))
	{
		return;
	}
	const auto Area = Shape->GetDesiredAreaClass();
	Entries.Add(FEntry{Shape, Shape->Bounds.GetBox(), Area && Area->IsChildOf(UNavArea_Null::StaticClass())});
	++Serial;
}

void UMaxNavObstacleSubsystem::Tick(float DeltaTime)
{
	const double Now = GetWorld()->GetTimeSeconds();
	if (Now < NextPoll)
	{
		return;
	}
	NextPoll = Now + 0.1;
	for (int32 I = Modifiers.Num() - 1; I >= 0; --I)
	{
		auto& Item = Modifiers[I];
		auto* Component = Item.Source.Get();
		if (!Component)
		{
			Modifiers.RemoveAtSwap(I);
			++Serial;
			continue;
		}
		const auto Bounds = Component->IsRegistered() && Component->IsNavigationRelevant() ? Component->GetNavigationBounds() : FBox(ForceInit);
		if (Bounds != Item.Bounds || Item.Area.Get() != Component->AreaClass.Get())
		{
			Item.Area = Component->AreaClass.Get();
			Item.Bounds = Bounds;
			++Serial;
		}
	}
	for (int32 I = Entries.Num() - 1; I >= 0; --I)
	{
		auto& Entry = Entries[I];
		auto* Shape = Entry.Shape.Get();
		if (!Shape)
		{
			Entries.RemoveAtSwap(I);
			++Serial;
			continue;
		}
		const FBox Box = Shape->IsRegistered() && Shape->bDynamicObstacle && Shape->CanEverAffectNavigation() ? Shape->Bounds.GetBox() : FBox(ForceInit);
		const auto Area = Shape->GetDesiredAreaClass();
		const bool Hard = Area && Area->IsChildOf(UNavArea_Null::StaticClass());
		if (Box.IsValid != Entry.Bounds.IsValid || !Box.Min.Equals(Entry.Bounds.Min, 1.) || !Box.Max.Equals(Entry.Bounds.Max, 1.) || Hard != Entry.bHard)
		{
			Entry.Bounds = Box;
			Entry.bHard = Hard;
			++Serial;
		}
	}
}

void UMaxNavObstacleSubsystem::ForEachArea(TFunctionRef<void(const FBox&, bool)> Visitor) const
{
	for (const auto& Entry : Entries)
	{
		if (Entry.Shape.IsValid() && Entry.Bounds.IsValid)
		{
			Visitor(Entry.Bounds, Entry.bHard);
		}
	}
	for (const auto& Modifier : Modifiers)
	{
		if (Modifier.Source.IsValid() && Modifier.Bounds.IsValid && Modifier.Area.IsValid())
		{
			Visitor(Modifier.Bounds, Modifier.Area->IsChildOf(UNavArea_Null::StaticClass()));
		}
	}
}

bool UMaxNavObstacleSubsystem::Test(FVector A, FVector B, bool bLeaving, double* Penalty) const
{
	const auto* Settings = GetDefault<UMaxNavProjectSettings>();
	const FVector Lift(0., 0., Settings->ProbeHeight);
	A += Lift;
	B += Lift;
	const float Radius = Settings->CapsuleRadius;
	for (const auto& Item : Modifiers)
	{
		const auto* Area = Item.Area.Get();
		if (!Area || !Item.Source.IsValid() || !Item.Bounds.IsValid)
		{
			continue;
		}
		const FBox Region = Item.Bounds.ExpandBy(FVector(Radius, Radius, 0.));
		if (!Region.IsInsideOrOn(A) && !Region.IsInsideOrOn(B) && !FMath::LineBoxIntersection(Region, A, B, B - A))
		{
			continue;
		}
		if (Area->IsChildOf(UNavArea_Null::StaticClass()))
		{
			if (bLeaving && Region.IsInsideOrOn(A) && !Region.IsInsideOrOn(B) && FVector::DotProduct(A - Region.GetCenter(), B - A) >= 0.)
			{
				continue;
			}
			return true;
		}
		if (Penalty && Area->IsChildOf(UNavArea_Obstacle::StaticClass()))
		{
			const auto* RegionClass = Area->GetDefaultObject<UNavArea>();
			*Penalty += FVector::Distance(A, B) * FMath::Max(0.f, RegionClass->DefaultCost - 1.f);
		}
	}
	for (const auto& Entry : Entries)
	{
		auto* Shape = Entry.Shape.Get();
		if (!Shape || !Shape->IsRegistered() || !Shape->CanEverAffectNavigation() || !Shape->bDynamicObstacle)
		{
			continue;
		}
		const FBox Box = Shape->Bounds.GetBox().ExpandBy(FVector(Radius, Radius, 0.));
		const FVector Origin = Shape->GetComponentLocation();
		const auto* Sphere = Cast<USphereComponent>(Shape);
		const double R2 = Sphere ? FMath::Square(double(Sphere->GetScaledSphereRadius())) : 0.;
		const bool Intersects = Sphere ? FMath::PointDistToSegmentSquared(Origin, A, B) < R2 : Box.IsInsideOrOn(A) || Box.IsInsideOrOn(B) || FMath::LineBoxIntersection(Box, A, B, B - A);
		if (!Intersects)
		{
			continue;
		}
		if (!Entry.bHard)
		{
			if (Penalty)
			{
				const auto Type = Shape->GetDesiredAreaClass();
				if (Type && Type->IsChildOf(UNavArea::StaticClass()))
				{
					auto* RegionClass = Type->GetDefaultObject<UNavArea>();
					*Penalty += FVector::Distance(A, B) * FMath::Max(0.f, RegionClass->DefaultCost - 1.f) + FMath::Max(0.f, RegionClass->GetFixedAreaEnteringCost());
				}
			}
			continue;
		}
		if (bLeaving && FVector::DotProduct(A - Origin, B - A) >= 0. &&
		    (Sphere ? FVector::DistSquared(A, Origin) < R2 && FVector::DistSquared(B, Origin) >= R2 : Box.IsInsideOrOn(A) && !Box.IsInsideOrOn(B)))
		{
			continue;
		}
		return true;
	}
	return false;
}
