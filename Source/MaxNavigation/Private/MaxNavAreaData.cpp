#include "MaxNavAreaData.h"
#include "MaxNavigationData.h"
#include "MaxNavProjectSettings.h"
#include "NavAreas/NavArea_Default.h"
#include "NavAreas/NavArea_Null.h"
#include "NavigationOctree.h"
#include "NavigationSystem.h"
#include "NavMesh/RecastQueryFilter.h"

namespace
{
// Instanced modifiers need their component transform. Convert once, before publication.
FAreaNavModifier WorldArea(const FAreaNavModifier& Shape, const FTransform& Transform)
{
	const auto Type = Shape.GetAreaClass();
	if (Shape.GetShapeType() == ENavigationShapeType::Box)
	{
		FBoxNavAreaData Box;
		Shape.GetBox(Box);
		return FAreaNavModifier(FBox::BuildAABB(Box.Origin, Box.Extent), Transform, Type);
	}
	if (Shape.GetShapeType() == ENavigationShapeType::Cylinder)
	{
		FCylinderNavAreaData Cylinder;
		Shape.GetCylinder(Cylinder);
		return FAreaNavModifier(Cylinder.Radius, Cylinder.Height, FTransform(Cylinder.Origin) * Transform, Type);
	}
	FConvexNavAreaData Hull;
	const bool bInstanced = Shape.GetShapeType() == ENavigationShapeType::InstancedConvex;
	if (bInstanced)
	{
		Shape.GetPerInstanceConvex(Transform, Hull);
	}
	else
	{
		Shape.GetConvex(Hull);
	}
	TArray<FVector> Points;
	for (const FVector& P : Hull.Points)
	{
		Points.Emplace(P.X, P.Y, Hull.MinZ);
		Points.Emplace(P.X, P.Y, Hull.MaxZ);
	}
	return FAreaNavModifier(Points, ENavigationCoordSystem::Unreal, bInstanced ? FTransform::Identity : Transform, Type);
}
}

void FMaxNavAreaData::Gather(AMaxNavigationData& Data, const FBox& Bounds, const FMaxNavAreaData* Old, TConstArrayView<FVector> Points)
{
	check(IsInGameThread());
	Radius = Data.GetConfig().AgentRadius;
	Lift = GetDefault<UMaxNavProjectSettings>()->ProbeHeight;
	DefaultFlags = GetDefault<UNavArea_Default>()->GetAreaFlags();
	DefaultFilter = Data.GetDefaultQueryFilter();
	if (Old)
	{
		// Only entries computed by prior searches exist. A publication never scans all graph edges.
		if (Old->Radius == Radius && Old->Lift == Lift && !Old->bWeighted)
		{
			const FVector Offset(0., 0., Lift);
			const FBox Expanded = Bounds.ExpandBy(FVector(Radius, Radius, 0.));
			FReadScopeLock Guard(Old->CacheLock);
			for (const auto& Pair : Old->Contacts)
			{
				const FVector A = Points[Pair.Key.X] + Offset;
				const FVector B = Points[Pair.Key.Y] + Offset;
				if (!Expanded.Intersect(FBox(A.ComponentMin(B), A.ComponentMax(B))))
				{
					Contacts.Add(Pair.Key, Pair.Value);
				}
			}
		}
		for (int32 I = 0; I < Old->Bindings.Num(); ++I)
		{
			const FBinding& Binding = Old->Bindings[I];
			if (!Bounds.Intersect(Binding.SourceBounds))
			{
				Areas.Add(Old->Areas[I]);
				Bindings.Add(Binding);
				bWeighted |= !Binding.bHard || Binding.Replace != INDEX_NONE;
			}
		}
	}
	auto* System = FNavigationSystem::GetCurrent<UNavigationSystemV1>(Data.GetWorld());
	if (!Bounds.IsValid || !System || !System->GetNavOctree())
	{
		return;
	}

	TArray<FNavigationOctreeElement> Elements;
	FNavigationOctreeFilter Selection;
	Selection.bIncludeAreas = true;
	System->FindElementsInNavOctree(Bounds, Selection, Elements);
	for (const auto& Element : Elements)
	{
		const FBox Source = Element.Bounds.GetBox();
		const FName Owner = GetFNameSafe(Element.GetSourceElement()->GetWeakUObject().Get());
		const auto Modifiers = Element.GetModifierForAgent(&Data.GetConfig());
		TArray<FTransform> Instances;
		const auto& Delegate = Element.Data->NavDataPerInstanceTransformDelegate;
		if (Delegate.IsBound())
		{
			Delegate.Execute(Source, Instances);
			if (!Instances.Num())
			{
				continue;
			}
		}

		for (const auto& Shape : Modifiers.GetAreas())
		{
			auto* Type = Shape.GetAreaClass().Get();
			if (!Type || !Type->IsChildOf(UNavArea::StaticClass()) || Shape.GetShapeType() == ENavigationShapeType::Unknown ||
			    Shape.GetApplyMode() == ENavigationAreaMode::ApplyInLowPass || Shape.GetApplyMode() == ENavigationAreaMode::ReplaceInLowPass)
			{
				continue;
			}
			const bool Hard = Type->IsChildOf(UNavArea_Null::StaticClass());
			const int32 Id = Data.GetAreaID(Type);
			const auto* Replace = Shape.GetAreaClassToReplace().Get();
			const int32 OldId = Replace ? Data.GetAreaID(Replace) : INDEX_NONE;
			if (Replace && OldId == INDEX_NONE)
			{
				continue;
			}
			const FBinding Binding{Source, Owner, Id, OldId, Type->GetDefaultObject<UNavArea>()->GetAreaFlags(), Hard};
			if (Instances.Num())
			{
				for (const auto& Transform : Instances)
				{
					Areas.Add(WorldArea(Shape, Transform));
					Bindings.Add(Binding);
				}
			}
			else if (Shape.GetShapeType() != ENavigationShapeType::InstancedConvex)
			{
				Areas.Add(Shape);
				Bindings.Add(Binding);
			}
			bWeighted |= !Hard || Replace != nullptr;
		}
	}
}

bool FMaxNavAreaData::CrossesObstacle(FIntPoint Edge, FVector A, FVector B, FName* Owner) const
{
	{
		FReadScopeLock Guard(CacheLock);
		if (const auto* Cached = Contacts.Find(Edge))
		{
			if (Owner)
			{
				*Owner = Cached->Owner;
			}
			return Cached->bBlocked;
		}
	}
	FContact Contact{NAME_None, false};
	for (int32 I = 0; I < Areas.Num(); ++I)
	{
		double Enter, Exit;
		if (Clip(I, A, B, Enter, Exit))
		{
			Contact = {Bindings[I].Owner, true};
			break;
		}
	}
	if (Owner)
	{
		*Owner = Contact.Owner;
	}
	FWriteScopeLock Guard(CacheLock);
	Contacts.Add(Edge, Contact);
	return Contact.bBlocked;
}

bool FMaxNavAreaData::Clip(int32 Index, FVector A, FVector B, double& Entry, double& Exit) const
{
	Entry = 0.;
	Exit = 1.;
	const FVector D = B - A;
	const auto& Area = Areas[Index];
	const FBox& Box = Area.GetBounds();
	if (!FBox(A.ComponentMin(B), A.ComponentMax(B)).ExpandBy(FVector(Radius, Radius, 0.)).Intersect(Box))
	{
		return false;
	}
	// Keep t in [0,1] where SignedDistance(A + t * D) >= 0.
	auto ClipPlane = [&](double Distance, double Change)
	{
		if (FMath::IsNearlyZero(Change))
		{
			return Distance >= 0.;
		}
		if (Change > 0.)
		{
			Entry = FMath::Max(Entry, -Distance / Change);
		}
		else
		{
			Exit = FMath::Min(Exit, -Distance / Change);
		}
		return Exit >= Entry;
	};
	auto Height = [&](double Bottom, double Top)
	{
		return ClipPlane(A.Z - Bottom, D.Z) && ClipPlane(Top - A.Z, -D.Z);
	};
	switch (Area.GetShapeType())
	{
	case ENavigationShapeType::Box:
		return Height(Box.Min.Z, Box.Max.Z) &&
			ClipPlane(A.X - Box.Min.X + Radius, D.X) && ClipPlane(Box.Max.X - A.X + Radius, -D.X) &&
			ClipPlane(A.Y - Box.Min.Y + Radius, D.Y) && ClipPlane(Box.Max.Y - A.Y + Radius, -D.Y);
	case ENavigationShapeType::Cylinder:
	{
		FCylinderNavAreaData C;
		Area.GetCylinder(C);
		if (!Height(C.Origin.Z, C.Origin.Z + C.Height))
		{
			return false;
		}
		const FVector Offset = A - C.Origin;
		const double L = D.SizeSquared2D();
		const double Along = Offset.X * D.X + Offset.Y * D.Y;
		const double R = Offset.SizeSquared2D() - FMath::Square(C.Radius + Radius);
		if (L < UE_DOUBLE_SMALL_NUMBER)
		{
			return R <= 0.;
		}
		const double Delta = Along * Along - L * R;
		if (Delta < 0.)
		{
			return false;
		}
		const double Half = FMath::Sqrt(Delta);
		Entry = FMath::Max(Entry, (-Along - Half) / L);
		Exit = FMath::Min(Exit, (-Along + Half) / L);
		return Exit >= Entry;
	}
	case ENavigationShapeType::Convex:
	{
		FConvexNavAreaData Hull;
		Area.GetConvex(Hull);
		if (Hull.Points.Num() < 3 || !Height(Hull.MinZ, Hull.MaxZ))
		{
			return false;
		}
		FVector Center = FVector::ZeroVector;
		for (const auto& Vertex : Hull.Points)
		{
			Center += Vertex;
		}
		Center /= Hull.Points.Num();
		FVector Prev = Hull.Points.Last();
		for (const FVector& Vertex : Hull.Points)
		{
			FVector N = FVector::CrossProduct(Vertex - Prev, FVector::UpVector).GetSafeNormal2D();
			if (N.Dot(Center - Prev) < 0.)
			{
				N *= -1.;
			}
			if (!ClipPlane(N.Dot(A - Prev) + Radius, N.Dot(D)))
			{
				return false;
			}
			Prev = Vertex;
		}
		return true;
	}
	default:
		return false;
	}
}

FMaxGraphQueryFilter::FMaxGraphQueryFilter(const FMaxNavAreaData& Data, const FSharedConstNavQueryFilter& Custom)
	: Areas(Data), Filter(Custom ? Custom.Get() : Data.DefaultFilter.Get())
{
	if (!Filter || !Filter->GetImplementation())
	{
		Filter = nullptr;
		return;
	}
	if (Filter == Data.DefaultFilter.Get())
	{
		// Only the provider's own filter is guaranteed to use the Recast implementation.
		Native = static_cast<const FRecastQueryFilter*>(Filter->GetImplementation());
	}
	else
	{
		Overrides.SetNumUninitialized(2 * RECAST_MAX_AREAS);
		Filter->GetAllAreaCosts(Overrides.GetData(), Overrides.GetData() + RECAST_MAX_AREAS, RECAST_MAX_AREAS);
	}
	for (int32 I = 0; I < RECAST_MAX_AREAS; ++I)
	{
		const double Cost = Native ? Native->getAreaCost(I) : Overrides[I];
		MinimumCost = FMath::Min(MinimumCost, FMath::Max(0., Cost));
	}
}

bool FMaxGraphQueryFilter::Price(int32 Id, uint16 Flags, double& Travel, double& Entry) const
{
	Travel = 1.;
	Entry = 0.;
	if (!Filter)
	{
		return true;
	}
	if (Id < 0 || Id >= RECAST_MAX_AREAS || !(Flags & Filter->GetIncludeFlags()) || (Flags & Filter->GetExcludeFlags()))
	{
		return false;
	}
	Travel = Native ? Native->getAreaCost(Id) : Overrides[Id];
#if WITH_FIXED_AREA_ENTERING_COST
	Entry = Native ? Native->getAreaFixedCost(Id) : Overrides[Id + RECAST_MAX_AREAS];
#endif
	return Travel >= 0. && Travel < DT_UNWALKABLE_POLY_COST && Entry >= 0. && Entry < DT_UNWALKABLE_POLY_COST;
}

bool FMaxGraphQueryFilter::Blocked(FVector A, FVector B, bool bLeaving, double* OutCost, FName* Blocker,
                                  int32 BaseArea, uint16 BaseFlags, bool bLink, FIntPoint Edge) const
{
	const double Length = FVector::Distance(A, B);
	A.Z += Areas.Lift;
	B.Z += Areas.Lift;
	if (Areas.Areas.IsEmpty() || (!Areas.bWeighted && !bLeaving && Edge.X >= 0))
	{
		if (!Areas.Areas.IsEmpty() && Areas.CrossesObstacle(Edge, A, B, Blocker))
		{
			return true;
		}
		double Travel, Entry;
		if (!Price(BaseArea, bLink ? BaseFlags : Areas.DefaultFlags, Travel, Entry))
		{
			return true;
		}
		if (OutCost)
		{
			*OutCost = Length * Travel + (bLink && BaseArea != RECAST_DEFAULT_AREA ? Entry : 0.);
		}
		return false;
	}
	struct FSpan { double Enter, Leave; int32 Area; };
	TArray<FSpan, TInlineAllocator<4>> Spans;
	TArray<double, TInlineAllocator<10>> Splits;
	Splits.Add(0.);
	Splits.Add(1.);
	for (int32 I = 0; I < Areas.Areas.Num(); ++I)
	{
		double Enter, Leave;
		if (!Areas.Clip(I, A, B, Enter, Leave))
		{
			continue;
		}
		const auto& Binding = Areas.Bindings[I];
		if (bLeaving && Enter == 0. && Leave < 1. &&
		    (A - Areas.Areas[I].GetBounds().GetCenter()).Dot(B - A) >= 0.)
		{
			continue;
		}
		if (Binding.bHard && Binding.Replace == INDEX_NONE)
		{
			if (Blocker)
			{
				*Blocker = Binding.Owner;
			}
			return true;
		}
		Spans.Add({Enter, Leave, I});
		Splits.Add(Enter);
		Splits.Add(Leave);
	}

	// Split overlapping volumes before charging distance and count entry only on an area change.
	Splits.Sort();
	double Total = 0.;
	int32 Previous = INDEX_NONE;
	for (int32 K = 1; K < Splits.Num(); ++K)
	{
		const double Width = Splits[K] - Splits[K-1];
		if (Width <= 0.)
		{
			continue;
		}
		const double T = Splits[K-1] + Width * .5;
		int32 Id = BaseArea;
		uint16 Flags = bLink ? BaseFlags : Areas.DefaultFlags;
		FName Name;
		for (const auto& Span : Spans)
		{
			const auto& Binding = Areas.Bindings[Span.Area];
			if (Span.Enter <= T && Span.Leave >= T && (Binding.Replace == INDEX_NONE || Binding.Replace == Id))
			{
				Id = Binding.bHard ? INDEX_NONE : Binding.Id;
				Name = Binding.Owner;
				Flags = Binding.Flags;
			}
		}
		double Travel, Entry;
		if (Id == INDEX_NONE || !Price(Id, Flags, Travel, Entry))
		{
			if (Blocker)
			{
				*Blocker = Name;
			}
			return true;
		}
		Total += Length * Width * Travel;
		if ((Previous != INDEX_NONE && Previous != Id) || (Previous == INDEX_NONE && bLink && Id != RECAST_DEFAULT_AREA))
		{
			Total += Entry;
		}
		Previous = Id;
	}
	if (OutCost)
	{
		*OutCost = Total;
	}
	return false;
}
