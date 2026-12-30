#include "MaxNavAreaData.h"
#include "MaxNavigationData.h"
#include "MaxNavProjectSettings.h"
#include "NavAreas/NavArea_Default.h"
#include "NavAreas/NavArea_Null.h"
#include "NavigationOctree.h"
#include "NavigationSystem.h"
#include "MaxNavGraph.h"
#include "MaxNavModifierTags.h"
#include "Components/SphereComponent.h"
#include "Algo/AnyOf.h"
#include "ProfilingDebugging/CpuProfilerTrace.h"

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

void FMaxNavTraversalData::Gather(AMaxNavigationData& Data, const FBox& Bounds, TConstArrayView<FBox> Dirty, const FMaxNavTraversalData* Old, TArray<FBox>& Changes)
{
	TRACE_CPUPROFILER_EVENT_SCOPE(MaxNavigation_GatherAreas);
	check(IsInGameThread());
	Radius = Data.GetConfig().AgentRadius;
	Lift = GetDefault<UMaxNavProjectSettings>()->ProbeHeight;
	DefaultFlags = GetDefault<UNavArea_Default>()->GetAreaFlags();
	DefaultFilter = Data.GetDefaultQueryFilter();
	if (Old)
	{
		for (const auto& Area : Old->Areas)
		{
			if (Algo::AnyOf(Dirty, [&](const FBox& Box) { return Box.Intersect(Area.SourceBounds); }))
			{
				Changes.Add(Area.Shape.GetBounds());
			}
			else
			{
				Areas.Add(Area);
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
	if (Old)
	{
		for (const FBox& Box : Dirty)
		{
			System->FindElementsInNavOctree(Box, Selection, Elements);
		}
	}
	else
	{
		System->FindElementsInNavOctree(Bounds, Selection, Elements);
	}
	TSet<const void*> Seen;
	for (const auto& Element : Elements)
	{
		// Disjoint updates can still reference a single compound or instanced source.
		bool bDuplicate = false;
		Seen.Add(&Element.Data.Get(), &bDuplicate);
		if (bDuplicate)
		{
			continue;
		}
		const FBox Source = Element.Bounds.GetBox();
		const auto* SourceObject = Element.GetSourceElement()->GetWeakUObject().Get();
		const FName Owner = GetFNameSafe(SourceObject);
		const auto* Sphere = Cast<USphereComponent>(SourceObject);
		const bool bCenterline = Sphere && Sphere->ComponentHasTag(MaxNavModifierTags::CenterlineSphere);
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
			const uint16 Flags = Type->GetDefaultObject<UNavArea>()->GetAreaFlags();
			auto Add = [&](const FAreaNavModifier& Geometry)
			{
				Areas.Add({Geometry, Source, Owner, Id, OldId, Flags, Hard, bCenterline});
				if (Old)
				{
					Changes.Add(Geometry.GetBounds());
				}
			};
			if (Instances.Num())
			{
				for (const auto& Transform : Instances)
				{
					Add(WorldArea(Shape, Transform));
				}
			}
			else if (Shape.GetShapeType() != ENavigationShapeType::InstancedConvex)
			{
				Add(Shape);
			}
		}
	}

	// Use the same order after a regional refresh as after a full build. Preserve authored
	// order within a source. Conditional replacements run after the ordinary areas.
	Areas.StableSort([](const FMaxNavAreaData& A, const FMaxNavAreaData& B)
	{
		if ((A.Replace == INDEX_NONE) != (B.Replace == INDEX_NONE))
		{
			return A.Replace == INDEX_NONE;
		}
		return A.Owner.LexicalLess(B.Owner);
	});
}

bool FMaxNavAreaData::Clip(FVector A, FVector B, double Radius, double& Entry, double& Exit) const
{
	Entry = 0.;
	Exit = 1.;
	const FVector D = B - A;
	const auto& Area = Shape;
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
		// UE exports sphere components as cylinders with their origin at the bottom.
		FVector Offset = A - C.Origin;
		FVector Direction = D;
		double Clearance = C.Radius;
		if (bCenterlineSphere)
		{
			Offset.Z -= C.Height * .5;
		}
		else
		{
			if (!Height(C.Origin.Z, C.Origin.Z + C.Height))
			{
				return false;
			}
			Offset.Z = Direction.Z = 0.;
			Clearance += Radius;
		}
		const double L = Direction.SizeSquared();
		const double Along = Offset.Dot(Direction);
		const double R = Offset.SizeSquared() - FMath::Square(Clearance);
		if (L < UE_DOUBLE_SMALL_NUMBER)
		{
			return bCenterlineSphere ? R < 0. : R <= 0.;
		}
		const double Delta = Along * Along - L * R;
		if (Delta < 0. || (bCenterlineSphere && Delta == 0.))
		{
			return false;
		}
		const double Half = FMath::Sqrt(Delta);
		Entry = FMath::Max(Entry, (-Along - Half) / L);
		Exit = FMath::Min(Exit, (-Along + Half) / L);
		return bCenterlineSphere ? Exit > Entry : Exit >= Entry;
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

namespace
{
/** Intersections in direction of traversal. Transient connectors use the same clipping rules. */
struct FOverlapSpan
{
	double First;
	double Last;
	const FMaxNavAreaData* Area;
};

using FOverlaps = TArray<FOverlapSpan, TInlineAllocator<4>>;

/** Resolve overlaps and replacement rules independently of the path owner's query filter. */
void ResolveIntervals(const FOverlaps& Spans, int32 Base, FMaxIntervals& Out)
{
	if (!Spans.Num())
	{
		return;
	}
	TArray<double, TInlineAllocator<8>> Cuts;
	for (const FOverlapSpan& S : Spans)
	{
		// Preserve even a tangential contact with an unconditional wall.
		if (S.Area->bHard && S.Area->Replace == INDEX_NONE)
		{
			Out.Add({S.First, S.Last, INDEX_NONE, 0, S.Area->Owner});
			return;
		}
		Cuts.Add(S.First);
		Cuts.Add(S.Last);
	}
	Cuts.Sort();
	for (int32 K = 1; K < Cuts.Num(); ++K)
	{
		const double Start = Cuts[K - 1];
		const double End = Cuts[K];
		if (End <= Start)
		{
			continue;
		}
		const FMaxNavAreaData* Winner = nullptr;
		int32 Id = Base;
		for (const auto& S : Spans)
		{
			if (S.First <= Start && S.Last >= End && (S.Area->Replace == INDEX_NONE || S.Area->Replace == Id))
			{
				Winner = S.Area;
				Id = Winner->bHard ? INDEX_NONE : Winner->Id;
			}
		}
		if (Winner)
		{
			if (Out.Num() && Out.Last().Id == Id && Out.Last().Flags == Winner->Flags && Out.Last().Owner == Winner->Owner && Out.Last().End == Start)
			{
				Out.Last().End = End;
			}
			else
			{
				Out.Add({Start, End, Id, Winner->Flags, Winner->Owner});
			}
		}
	}
}

/** Keep the original escape exception on the first connector only. */
void CollectOverlaps(const FMaxNavTraversalData& Data, FVector A, FVector B, bool bLeaving, FOverlaps& Out)
{
	A.Z += Data.Lift;
	B.Z += Data.Lift;
	for (const auto& Area : Data.Areas)
	{
		double First, Last;
		if (!Area.Clip(A, B, Data.Radius, First, Last))
		{
			continue;
		}
		if (bLeaving && First == 0. && Last < 1. && (A - (Area.bCenterlineSphere
			? Area.SourceBounds.GetCenter() : Area.Shape.GetBounds().GetCenter())).Dot(B - A) >= 0.)
		{
			continue;
		}
		Out.Add({First, Last, &Area});
	}
}
}

void FMaxNavTraversalData::Compile(const FMaxNavGraph& Graph, const FMaxNavTraversalData* Old, TConstArrayView<FBox> Changes)
{
	TRACE_CPUPROFILER_EVENT_SCOPE(MaxNavigation_CompileIntervals);
	const int32 Count = FMath::DivideAndRoundUp(Graph.Segments.Num(), PageSize);
	TSet<int32> Dirty;
	if (Old && Old->Pages.Num() == Count && Old->Radius == Radius && Old->Lift == Lift)
	{
		Pages = Old->Pages;
		for (const FBox& Box : Changes)
		{
			Graph.CollectSegments(FootBounds(Box), Dirty);
		}
	}
	else
	{
		Pages.Reset();
		Pages.SetNum(Count);
		for (const FMaxNavAreaData& Area : Areas)
		{
			Graph.CollectSegments(FootBounds(Area.Shape.GetBounds()), Dirty);
		}
	}

	// Copy a sparse page at most once and only if its resolved contents actually change.
	TMap<int32, TSharedPtr<FPage>> Updates;
	for (int32 Id : Dirty)
	{
		const auto& S = Graph.Segments[Id];
		FOverlaps Overlaps;
		CollectOverlaps(*this, Graph.Positions[S.A], Graph.Positions[S.B], false, Overlaps);
		const int32 Page = Id / PageSize;
		const FPage* Previous = Pages[Page].Get();
		auto Writable = [&]() -> FPage&
		{
			auto& Copy = Updates.FindOrAdd(Page);
			if (!Copy)
			{
				Copy = Previous ? MakeShared<FPage>(*Previous) : MakeShared<FPage>();
			}
			return *Copy;
		};

		FMaxIntervals Standard;
		ResolveIntervals(Overlaps, RECAST_DEFAULT_AREA, Standard);
		const auto* Was = Previous ? Previous->Default.Find(Id) : nullptr;
		if (Was ? *Was != Standard : Standard.Num() > 0)
		{
			if (Standard.IsEmpty())
			{
				Writable().Default.Remove(Id);
			}
			else
			{
				Writable().Default.Add(Id, Standard);
			}
		}
		if (!Graph.bHasLinks)
		{
			continue;
		}

		// Parallel links with distinct base areas can resolve the same Replace modifier differently.
		const bool bConditional = Overlaps.ContainsByPredicate([](const FOverlapSpan& Span) { return Span.Area->Replace != INDEX_NONE; });
		if (!bConditional && (!Previous || Previous->Replacements.IsEmpty()))
		{
			continue;
		}
		TArray<int32, TInlineAllocator<2>> Bases;
		for (int32 Node : {S.A, S.B})
		{
			for (const auto& Edge : Graph.Outgoing[Node])
			{
				if (Edge.Segment == Id && Edge.AreaId != INDEX_NONE && Edge.AreaId != RECAST_DEFAULT_AREA)
				{
					Bases.AddUnique(Edge.AreaId);
				}
			}
		}
		for (int32 Base : Bases)
		{
			const FIntPoint Key(Id, Base);
			FMaxIntervals Alternative;
			if (bConditional)
			{
				ResolveIntervals(Overlaps, Base, Alternative);
			}
			const auto* Prior = Previous ? Previous->Replacements.Find(Key) : nullptr;
			if (!bConditional || Alternative == Standard)
			{
				if (Prior)
				{
					Writable().Replacements.Remove(Key);
				}
			}
			else if (!Prior || *Prior != Alternative)
			{
				Writable().Replacements.Add(Key, MoveTemp(Alternative));
			}
		}
	}
	for (auto& Pair : Updates)
	{
		Pages[Pair.Key] = Pair.Value->Default.IsEmpty() && Pair.Value->Replacements.IsEmpty() ? nullptr : Pair.Value;
	}
}

const FMaxIntervals* FMaxNavTraversalData::Find(int32 Segment, int32 Base) const
{
	const int32 Index = Segment / PageSize;
	if (Pages.IsValidIndex(Index) && Pages[Index])
	{
		const FPage& Page = *Pages[Index];
		if (Base != RECAST_DEFAULT_AREA)
		{
			if (const auto* Alternate = Page.Replacements.Find(FIntPoint(Segment, Base)))
			{
				return Alternate;
			}
		}
		return Page.Default.Find(Segment);
	}
	return nullptr;
}

FMaxGraphQueryFilter::FMaxGraphQueryFilter(const FMaxNavTraversalData& Data, const FSharedConstNavQueryFilter& Custom)
	: Areas(Data), Filter(Custom ? Custom.Get() : Data.DefaultFilter.Get())
{
	if (!Filter || !Filter->GetImplementation())
	{
		Filter = nullptr;
		return;
	}
	Include = Filter->GetIncludeFlags();
	Exclude = Filter->GetExcludeFlags();
	Filter->GetAllAreaCosts(TravelCosts, EntryCosts, RECAST_MAX_AREAS);
	for (float Cost : TravelCosts)
	{
		MinimumCost = FMath::Min(MinimumCost, FMath::Max(0., double(Cost)));
	}
}

bool FMaxGraphQueryFilter::EvaluateIntervals(const FMaxIntervals* Intervals, bool bReverse, double Length, double* OutCost, FName* Blocker, int32 BaseArea, uint16 Flags, bool bLink) const
{
	int32 Previous = INDEX_NONE;
	double Total = 0.;
	auto Charge = [&](int32 Id, uint16 Mask, double Width, FName Owner)
	{
		if (Id < 0 || Id >= RECAST_MAX_AREAS || (Filter && (!(Mask & Include) || (Mask & Exclude) ||
			!(TravelCosts[Id] >= 0.f && TravelCosts[Id] < FLT_MAX) || !(EntryCosts[Id] >= 0.f && EntryCosts[Id] < FLT_MAX))))
		{
			if (Blocker)
			{
				*Blocker = Owner;
			}
			return false;
		}
		Total += Length * Width * (Filter ? TravelCosts[Id] : 1.f);
		if (Filter && Id != Previous && (Previous != INDEX_NONE || (bLink && Id != RECAST_DEFAULT_AREA)))
		{
			Total += EntryCosts[Id];
		}
		Previous = Id;
		return true;
	};

	double Cursor = 0.;
	if (Intervals)
	{
		for (int32 K = 0; K < Intervals->Num(); ++K)
		{
			const auto& Span = (*Intervals)[bReverse ? Intervals->Num() - 1 - K : K];
			const double Start = bReverse ? 1. - Span.End : Span.Start;
			if (Start > Cursor && !Charge(BaseArea, Flags, Start - Cursor, NAME_None))
			{
				return true;
			}
			if (!Charge(Span.Id, Span.Flags, Span.End - Span.Start, Span.Owner))
			{
				return true;
			}
			Cursor = bReverse ? 1. - Span.Start : Span.End;
		}
	}
	if (Cursor < 1. && !Charge(BaseArea, Flags, 1. - Cursor, NAME_None))
	{
		return true;
	}
	if (OutCost)
	{
		*OutCost = Total;
	}
	return false;
}

bool FMaxGraphQueryFilter::BlockedEdge(int32 Segment, bool bReverse, double Length, double& OutCost, FName* Blocker, int32 BaseArea, uint16 Flags, bool bLink) const
{
	return EvaluateIntervals(Areas.Find(Segment, BaseArea), bReverse, Length, &OutCost, Blocker, BaseArea, bLink ? Flags : Areas.DefaultFlags, bLink);
}

bool FMaxGraphQueryFilter::Blocked(FVector A, FVector B, bool bLeaving, double* OutCost, FName* Blocker, int32 BaseArea, uint16 BaseFlags, bool bLink) const
{
	FOverlaps Overlaps;
	CollectOverlaps(Areas, A, B, bLeaving, Overlaps);
	FMaxIntervals Intervals;
	ResolveIntervals(Overlaps, BaseArea, Intervals);
	return EvaluateIntervals(&Intervals, false, FVector::Distance(A, B), OutCost, Blocker, BaseArea, bLink ? BaseFlags : Areas.DefaultFlags, bLink);
}
