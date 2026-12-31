#include "MaxNavigationData.h"
#include "MaxNavGraph.h"
#include "MaxNavigationSystem.h"
#include "MaxNavProjectSettings.h"
#include "NavMesh/RecastNavMeshGenerator.h"
#include "EngineUtils.h"
#include "Engine/Level.h"
#include "Navigation/NavLinkProxy.h"

const FNavPathType FMaxNavigationPath::Type;

namespace
{
/** Compare the precise filter cost for a remaining leg. A point reference alone does not
 * identify a connector after smoothing or handoff to a surface path. */
bool LegChanged(const FMaxNavGraph& Graph, const FNavPathPoint& Start, const FNavPathPoint& End, bool bFirst,
                const FMaxGraphQueryFilter& Before, const FMaxGraphQueryFilter& After)
{
	double OldCost = 0.;
	double NewCost = 0.;
	const auto IsAnchor = [&](const FNavPathPoint& Point)
	{
		return Point.NodeRef > 0 && Point.NodeRef <= NavNodeRef(Graph.Positions.Num()) &&
			Graph.Positions[int32(Point.NodeRef) - 1].Equals(Point.Location, .01);
	};
	if (IsAnchor(Start) && IsAnchor(End))
	{
		const int32 A = int32(Start.NodeRef) - 1;
		const int32 B = int32(End.NodeRef) - 1;
		bool bFound = false;
		for (const auto& Edge : Graph.Outgoing[A])
		{
			if (Edge.To != B)
			{
				continue;
			}
			if (Start.CustomNavLinkId.IsValid() && (!Graph.LinkIds.IsValidIndex(Edge.Link) || Graph.LinkIds[Edge.Link] != Start.CustomNavLinkId))
			{
				continue;
			}
			bFound = true;
			const auto& S = Graph.Segments[Edge.Segment];
			const bool bLink = Edge.AreaId != INDEX_NONE;
			const int32 BaseArea = bLink ? Edge.AreaId : RECAST_DEFAULT_AREA;
			const bool WasBlocked = Before.BlockedEdge(Edge.Segment, A == S.B, S.Length, OldCost, nullptr, BaseArea, Edge.Flags, bLink);
			const bool IsBlocked = After.BlockedEdge(Edge.Segment, A == S.B, S.Length, NewCost, nullptr, BaseArea, Edge.Flags, bLink);
			if (WasBlocked != IsBlocked || (!IsBlocked && !FMath::IsNearlyEqual(OldCost, NewCost)))
			{
				return true;
			}
		}
		if (bFound)
		{
			return false;
		}
	}
	const bool WasBlocked = Before.Blocked(Start.Location, End.Location, bFirst, &OldCost);
	const bool IsBlocked = After.Blocked(Start.Location, End.Location, bFirst, &NewCost);
	return WasBlocked != IsBlocked || (!IsBlocked && !FMath::IsNearlyEqual(OldCost, NewCost));
}
}

FVector::FReal FMaxNavigationPath::GetCostFromIndex(int32 Index) const
{
	if (Index <= 0)
	{
		return Cost;
	}
	return CumulativeCosts.IsValidIndex(Index) ? FMath::Max(0., Cost - CumulativeCosts[Index]) : 0.;
}

FVector::FReal FMaxNavigationPath::GetCostFromNode(NavNodeRef Node) const
{
	const int32 Index = GetPathPoints().IndexOfByPredicate([Node](const FNavPathPoint& Point){ return Point.NodeRef == Node; });
	return Index == INDEX_NONE ? 0. : GetCostFromIndex(Index);
}

FName AMaxNavigationData::GetPointAddress(NavNodeRef Ref) const
{
	const auto View = Read();
	return View && Ref > 0 && Ref <= NavNodeRef(View->Names.Num()) ? View->Names[int32(Ref)-1] : NAME_None;
}

void AMaxNavigationData::GetReachablePoints(FVector Feet, const UObject* Querier, FSharedConstNavQueryFilter Filter, TSet<FName>& Out) const
{
	Out.Reset();
	TSharedPtr<const FMaxNavTraversalData> Modifiers;
	const auto View = Read(&Modifiers);
	if (View)
	{
		TSet<int32> Denied;
		View->DeniedLinks(Querier, Denied);
		FPathFindingQueryData Request(Querier, Feet, Feet, Filter);
		FMaxNavConstraints Constraints;
		Constraints.DeniedLinks = &Denied;
		const auto Hazards = ActiveHazards;
		if (Hazards)
		{
			Constraints.Hazards = MakeArrayView(*Hazards);
		}
		const auto Seen = View->Reachable(Request, Constraints, GetWorld(), *Modifiers);
		for (TConstSetBitIterator<> It(Seen); It; ++It)
		{
			Out.Add(View->Names[It.GetIndex()]);
		}
	}
}

void AMaxNavigationData::UpdateHazards(TArray<FSphere> NewHazards)
{
	check(IsInGameThread());
	if (ActiveHazards ? *ActiveHazards == NewHazards : NewHazards.IsEmpty())
	{
		return;
	}
	const auto Zones = MakeShared<TArray<FSphere>, ESPMode::ThreadSafe>(MoveTemp(NewHazards));
	{
		FWriteScopeLock Guard(GraphLock);
		ActiveHazards = Zones;
		++Revision;
	}
	TArray<FNavPathSharedPtr> Changed;
	{
		FScopeLock Lock(&ActivePathsLock);
		for (const auto& Weak : ActivePaths)
		{
			auto Path = Weak.Pin();
			const auto* Route = Path ? Path->CastPath<FMaxNavigationPath>() : nullptr;
			if (!Route || !Path->IsValid())
			{
				continue;
			}
			const auto& Steps = Route->GetPathPoints();
			bool Dirty = Route->Info.bDanger || Route->IsPartial();
			for (int32 I = Route->FirstRemainingSegment + 1; I < Steps.Num() && !Dirty; ++I)
			{
				const FVector Lift(0, 0, GetDefault<UMaxNavProjectSettings>()->ProbeHeight);
				Dirty = Zones->ContainsByPredicate([&](const FSphere& H)
				{
					return FMath::PointDistToSegmentSquared(H.Center, Steps[I-1].Location + Lift, Steps[I].Location + Lift) < FMath::Square(H.W);
				});
			}
			if (Dirty)
			{
				Changed.Add(Path);
			}
		}
	}
	for (auto& Path : Changed)
	{
		Path->Invalidate();
	}
}

/** Graph rebuilds publish a new snapshot. No Detour tiles are scheduled in graph-only worlds. */
class FMaxGraphGenerator final : public FRecastNavMeshGenerator
{
public:
	// A pure directed graph has no tile bounds or build tasks.
	virtual void Init() override
	{
	}

	virtual bool RebuildAll() override
	{
		GraphOwner.RefreshGraph(true);
		return true;
	}

	virtual void OnNavigationBoundsChanged() override
	{
	}

	virtual void RebuildDirtyAreas(const TArray<FNavigationDirtyArea>&) override
	{
	}

	virtual void TickAsyncBuild(float) override
	{
	}

	virtual void EnsureBuildCompletion() override
	{
	}

	virtual void CancelBuild() override
	{
	}

	virtual bool IsBuildInProgressCheckDirty() const override
	{
		return false;
	}

	explicit FMaxGraphGenerator(AMaxNavigationData& Owner) : FRecastNavMeshGenerator(Owner), GraphOwner(Owner)
	{
	}

private:
	AMaxNavigationData& GraphOwner;
};

AMaxNavigationData::AMaxNavigationData(const FObjectInitializer& Init) : Super(Init)
{
	// A static Recast provider lets UE discard the navigation octree in game worlds.
	// Keep only dynamic modifiers for graph routing without enabling runtime geometry builds.
	RuntimeGeneration = ERuntimeGenerationType::DynamicModifiersOnly;
	if (!IsTemplate())
	{
		FindPathImplementation = &Search;
		FindHierarchicalPathImplementation = &Search;
		TestPathImplementation = &Test;
		TestHierarchicalPathImplementation = &Test;
		RaycastImplementationWithAdditionalResults = &Ray;
	}
}

void AMaxNavigationData::OnRegistered()
{
	Super::OnRegistered();
	Fragments.Reset();
	if (const auto* Source = UMaxNavigationSourceData::Find(GetWorld()); Source && Source->bIncludeStreamingLevels)
	{
		for (ULevel* Level : GetWorld()->GetLevels())
		{
			if (Level && Level->bIsVisible && !Level->IsPersistentLevel() && UMaxNavigationSourceData::FindOnLevel(Level))
			{
				Fragments.AddUnique(Level);
			}
		}
	}
	RefreshGraph(true);
}

void AMaxNavigationData::OnStreamingLevelAdded(ULevel* Level, UWorld* World)
{
	Super::OnStreamingLevelAdded(Level, World);
	const auto* Source = UMaxNavigationSourceData::Find(World);
	if (Source && Source->bIncludeStreamingLevels && Level && !Level->IsPersistentLevel() &&
	    UMaxNavigationSourceData::FindOnLevel(Level) && !Fragments.Contains(Level))
	{
		Fragments.Add(Level);
		RefreshGraph(true);
	}
}

void AMaxNavigationData::OnStreamingLevelRemoved(ULevel* Level, UWorld* World)
{
	Super::OnStreamingLevelRemoved(Level, World);
	if (Fragments.RemoveAll([Level](const auto& Entry)
	                        { return !Entry.IsValid() || Entry.Get() == Level; }))
	{
		RefreshGraph(true);
	}
}

FRecastNavMeshGenerator* AMaxNavigationData::CreateGeneratorInstance()
{
	auto* System = FNavigationSystem::GetCurrent<UNavigationSystemV1>(GetWorld());
	if (System && !UMaxNavigationSystem::UsesSurface(*GetWorld(), System->GetSupportedAgentIndex(this)))
	{
		bGraphOnly = true;
		return new FMaxGraphGenerator(*this);
	}
	bGraphOnly = false;
	return Super::CreateGeneratorInstance();
}

void AMaxNavigationData::RebuildAll()
{
	auto* System = FNavigationSystem::GetCurrent<UNavigationSystemV1>(GetWorld());
	if (System && bGraphOnly == UMaxNavigationSystem::UsesSurface(*GetWorld(), System->GetSupportedAgentIndex(this)))
	{
		ConditionalConstructGenerator();
	}
	Super::RebuildAll();
	if (!bGraphOnly)
	{
		RefreshGraph(true);
	}
}

bool AMaxNavigationData::NeedsRebuild() const
{
	return GetWorld() && UMaxNavigationSystem::UsesSurface(*GetWorld(), INDEX_NONE) && Super::NeedsRebuild();
}

AMaxNavigationData* AMaxNavigationData::ForAgent(UWorld* World, int32 AgentIndex)
{
	auto* Nav = FNavigationSystem::GetCurrent<UNavigationSystemV1>(World);
	if (!Nav)
	{
		return nullptr;
	}
	auto* Owner = Cast<AMaxNavigationData>(Nav->GetSupportedAgents().IsValidIndex(AgentIndex)
	                                           ? Nav->GetNavDataForProps(Nav->GetSupportedAgents()[AgentIndex])
	                                           : Nav->GetDefaultNavDataInstance(FNavigationSystem::DontCreate));
	return Owner;
}

bool AMaxNavigationData::IsBlocked(FVector Start, FVector End, bool bLeaving, FSharedConstNavQueryFilter Filter) const
{
	TSharedPtr<const FMaxNavTraversalData> Data;
	Read(&Data);
	return Data && FMaxGraphQueryFilter(*Data, Filter).Blocked(Start, End, bLeaving);
}

void AMaxNavigationData::ForEachArea(TFunctionRef<void(const FBox&, bool)> Visitor) const
{
	TSharedPtr<const FMaxNavTraversalData> Data;
	Read(&Data);
	if (Data)
	{
		for (const auto& Area : Data->Areas)
		{
			Visitor(Area.Shape.GetBounds(), Area.bHard);
		}
	}
}

TSharedPtr<const FMaxNavGraph, ESPMode::ThreadSafe> AMaxNavigationData::Read(TSharedPtr<const FMaxNavTraversalData>* OutAreas) const
{
	FReadScopeLock Guard(GraphLock);
	if (OutAreas)
	{
		*OutAreas = AreaData;
	}
	return Published;
}

void AMaxNavigationData::RefreshGraph(bool bForce)
{
	Publish(bForce, {});
}

void AMaxNavigationData::Publish(bool bForce, TConstArrayView<FBox> Dirty)
{
	TRACE_CPUPROFILER_EVENT_SCOPE(MaxNavigation_PublishChanges);
	check(IsInGameThread());
	UWorld* World = GetWorld();
	auto* System = FNavigationSystem::GetCurrent<UNavigationSystemV1>(World);
	if (!World || !System || World->bIsTearingDown)
	{
		return;
	}
	TSharedPtr<const FMaxNavTraversalData> BeforeAreas;
	const auto Current = Read(&BeforeAreas);
	auto Next = Current;
	if (!bForce && Current && Current->LinkSignature != FMaxNavGraph::GetLinkSignature(*World, Current->AgentIndex))
	{
		bForce = true;
	}
	if (bForce || !Current)
	{
		auto Built = MakeShared<FMaxNavGraph>();
		Built->Build(*World, UMaxNavigationSourceData::Find(World), FMath::Max(0, System->GetSupportedAgentIndex(this)), Fragments, this);
		Next = Built;
	}
	const bool bRegional = !bForce && BeforeAreas && !Dirty.IsEmpty() &&
		BeforeAreas->Radius == GetConfig().AgentRadius && BeforeAreas->Lift == Next->Lift;
	const FBox Bounds = Next->Bounds.IsValid ? Next->Bounds.ExpandBy(1500.) : FBox(ForceInit);
	TArray<FBox> Local;
	if (bRegional)
	{
		for (const FBox& Box : Dirty)
		{
			if (Bounds.IsValid && Box.Intersect(Bounds))
			{
				Local.AddUnique(Box);
			}
		}
		if (Local.IsEmpty())
		{
			return;
		}
	}
	const auto* Prior = bRegional ? BeforeAreas.Get() : nullptr;
	auto AfterAreas = MakeShared<FMaxNavTraversalData>();
	TArray<FBox> Changes;
	AfterAreas->Gather(*this, Bounds, Local, Prior, Changes);
	if (bRegional && Changes.IsEmpty())
	{
		return;
	}
	AfterAreas->Compile(*Next, Prior, Changes);
	for (auto& Box : Changes)
	{
		Box = AfterAreas->FootBounds(Box);
	}
	{
		FWriteScopeLock Guard(GraphLock);
		Published = Next;
		AreaData = AfterAreas;
		++Revision;
	}
	if (!Current)
	{
		return;
	}
	auto Affected = [&](const FBox& Box)
	{
		return !bRegional || Changes.ContainsByPredicate([&](const FBox& Region) { return Region.Intersect(Box); });
	};
	TArray<FNavPathSharedPtr> Changed;
	{
		FScopeLock Lock(&ActivePathsLock);
		for (const auto& Weak : ActivePaths)
		{
			const auto Path = Weak.Pin();
			if (!Path || !Path->IsValid() || !Path->CastPath<FMaxNavigationPath>())
			{
				continue;
			}
			const auto& Steps = Path->GetPathPoints();
			const auto* Route = Path->CastPath<FMaxNavigationPath>();
			// A partial route stops short of its barrier. Always retry it when that cut changes.
			if (bForce || (Path->IsPartial() && (!Route->Info.RejectedBounds.IsValid || Affected(Route->Info.RejectedBounds))))
			{
				Changed.Add(Path);
				continue;
			}
			TOptional<FMaxGraphQueryFilter> OldQuery;
			TOptional<FMaxGraphQueryFilter> NewQuery;
			for (int32 I = Route->FirstRemainingSegment + 1; I < Steps.Num(); ++I)
			{
				const FVector Start = Steps[I-1].Location;
				const FVector End = Steps[I].Location;
				if (!Affected(FBox(Start.ComponentMin(End), Start.ComponentMax(End))))
				{
					continue;
				}
				if (!OldQuery)
				{
					OldQuery.Emplace(*BeforeAreas, Path->GetFilter());
					NewQuery.Emplace(*AfterAreas, Path->GetFilter());
				}
				if (Path->IsPartial() || LegChanged(*Next, Steps[I - 1], Steps[I], I == 1, *OldQuery, *NewQuery) ||
				    (Steps[I - 1].CustomNavLinkId.IsValid() && !Next->Smart.FindKey(Steps[I - 1].CustomNavLinkId)))
				{
					Changed.Add(Path);
					break;
				}
			}
		}
	}
	for (const auto& Path : Changed)
	{
		Path->Invalidate();
	}
}

void AMaxNavigationData::RebuildDirtyAreas(const TArray<FNavigationDirtyArea>& DirtyAreas)
{
	Super::RebuildDirtyAreas(DirtyAreas);
	if (!DirtyAreas.IsEmpty())
	{
		TArray<FBox, TInlineAllocator<8>> Boxes;
		for (const auto& Area : DirtyAreas)
		{
			if (Area.Bounds.IsValid)
			{
				Boxes.Add(Area.Bounds);
			}
		}
		Publish(false, Boxes);
	}
}

FPathFindingResult AMaxNavigationData::SearchSurface(const FNavAgentProperties& Agent, const FPathFindingQuery& Query)
{
	return ARecastNavMesh::FindPath(Agent, Query);
}

FPathFindingResult AMaxNavigationData::Search(const FNavAgentProperties& Agent, const FPathFindingQuery& Query)
{
	TRACE_CPUPROFILER_EVENT_SCOPE(MaxNavigation_FindPath);
	return RunQuery(Agent, Query, nullptr);
}

FPathFindingResult AMaxNavigationData::RunQuery(const FNavAgentProperties& Agent, const FPathFindingQuery& Query, int32* TestVisited)
{
	if (Query.StartLocation.ContainsNaN() || Query.EndLocation.ContainsNaN() || Query.CostLimit < 0.)
	{
		return ENavigationQueryResult::Error;
	}
	const auto* Self = Cast<AMaxNavigationData>(Query.NavData.Get());
	TSharedPtr<const FMaxNavTraversalData> Data;
	const auto View = Self ? Self->Read(&Data) : nullptr;
	if (!View)
	{
		return ENavigationQueryResult::Error;
	}
	if (View->Positions.IsEmpty())
	{
		if (View->Resolve(Query.StartLocation).Mode == EMaxRouteMode::Waypoints)
		{
			return ENavigationQueryResult::Fail;
		}
		if (TestVisited && Query.CostLimit == TNumericLimits<double>::Max())
		{
			return ARecastNavMesh::TestPath(Agent, Query, TestVisited) ? ENavigationQueryResult::Success : ENavigationQueryResult::Fail;
		}
		if (TestVisited)
		{
			FPathFindingQuery Probe = Query;
			Probe.PathInstanceToFill.Reset();
			Probe.SetAllowPartialPaths(false);
			const auto Found = SearchSurface(Agent, Probe);
			return Found.IsSuccessful() && Found.Path && !Found.IsPartial() && Found.Path->GetCost() <= Query.CostLimit ?
				ENavigationQueryResult::Success : ENavigationQueryResult::Fail;
		}
		return SearchSurface(Agent, Query);
	}
	UWorld* World = IsInGameThread() ? Self->GetWorld() : nullptr;
	FPathFindingResult Out(ENavigationQueryResult::Fail);
	auto* Intent = Query.PathInstanceToFill ? Query.PathInstanceToFill->CastPath<FMaxNavigationPath>() : nullptr;
	FPathFindingQueryData Request = Query;
	FMaxNavConstraints Constraints;
	if (TestVisited)
	{
		Request.bAllowPartialPaths = false;
	}
	if (Intent)
	{
		Constraints.Exact = Intent->Exact;
		Constraints.Deferred = Intent->Deferred;
		if (!Constraints.Exact.IsNone())
		{
			const auto* Node = View->Addresses.Find(Constraints.Exact);
			if (!Node)
			{
				return Out;
			}
			Request.EndLocation = View->Positions[*Node];
		}
	}
	TSet<int32> Denied;
	if (World && !View->LinkOwners.IsEmpty())
	{
		View->DeniedLinks(Query.Owner.Get(), Denied);
		Constraints.DeniedLinks = &Denied;
	}
	TSharedPtr<const TArray<FSphere>, ESPMode::ThreadSafe> Hazards;
	{
		FReadScopeLock Guard(Self->GraphLock);
		Hazards = Self->ActiveHazards;
	}
	if (Hazards)
	{
		Constraints.Hazards = MakeArrayView(*Hazards);
	}
	auto Answer = View->Plan(*Self, World, Agent, Query, Request, Constraints, *Data, Intent ? Intent->MoveId : 0, TestVisited);
	const auto& Points = Answer.GetPoints();
	// A worker may finish after a level streamed out or a door changed during the search.
	if (!World)
	{
		FReadScopeLock Guard(Self->GraphLock);
		if (View != Self->Published || Hazards != Self->ActiveHazards)
		{
			return Out;
		}
		if (Data != Self->AreaData)
		{
			if (TestVisited)
			{
				return Out;
			}
			const FMaxGraphQueryFilter Limit(*Data, Query.QueryFilter);
			// An opened gate can make a partial result obsolete even when the prefix is still clear.
			if (!Answer.bComplete)
			{
				return Out;
			}
			const FMaxGraphQueryFilter Latest(*Self->AreaData, Query.QueryFilter);
			for (int32 I = 1; I < Points.Num(); ++I)
			{
				if (LegChanged(*View, Points[I - 1], Points[I], I == 1, Limit, Latest))
				{
					return Out;
				}
			}
		}
	}
	if (TestVisited)
	{
		return Answer.bComplete && Answer.Cost <= Query.CostLimit ? ENavigationQueryResult::Success : ENavigationQueryResult::Fail;
	}
	if (Intent)
	{
		Intent->Info = Answer.Info;
	}
	if (Points.IsEmpty() || Answer.Cost > Query.CostLimit || (!Answer.bComplete && (!Query.bAllowPartialPaths || Points.Num() < 2)))
	{
		return Out;
	}
	if (Answer.SurfacePath && !Query.PathInstanceToFill)
	{
		Out.Path = Answer.SurfacePath;
		// A surface corridor may reach its projection yet fall short of the requested goal.
		Out.Path->SetIsPartial(!Answer.bComplete);
	}
	else
	{
		Out.Path = Query.PathInstanceToFill;
		if (!Out.Path)
		{
			Out.Path = Self->CreatePathInstance<FMaxNavigationPath>(Query);
		}
		else
		{
			Out.Path->ResetForRepath();
		}
		if (Answer.SurfacePath)
		{
			Out.Path->GetPathPoints() = Points;
		}
		else
		{
			Out.Path->GetPathPoints() = MoveTemp(Answer.Points);
		}
		if (Out.Path->GetPathPoints().Num() == 1)
		{
			Out.Path->GetPathPoints().Emplace(Query.EndLocation);
		}
		if (auto* Route = Out.Path->CastPath<FMaxNavigationPath>())
		{
			Route->Cost = Answer.Cost;
			Route->Info = Answer.Info;
			Route->FirstRemainingSegment = 0;
			Route->CumulativeCosts = MoveTemp(Answer.CumulativeCosts);
			if (Answer.SurfacePath)
			{
				Route->CumulativeCosts.Reset();
				for (int32 I = 0; I < Route->GetPathPoints().Num(); ++I)
				{
					Route->CumulativeCosts.Add(Route->Cost - Answer.SurfacePath->GetCostFromIndex(I));
				}
			}
			Route->bUsedRecast = Answer.bUsedRecast;
			Route->bFallback = Answer.bFallback;
		}
		Out.Path->SetIsPartial(!Answer.bComplete);
		Out.Path->MarkReady();
	}
	Out.Result = ENavigationQueryResult::Success;
	return Out;
}

bool AMaxNavigationData::Test(const FNavAgentProperties& Agent, const FPathFindingQuery& Query, int32* Visited)
{
	TRACE_CPUPROFILER_EVENT_SCOPE(MaxNavigation_TestPath);
	int32 Count = 0;
	const bool bFound = RunQuery(Agent, Query, &Count).IsSuccessful();
	if (Visited)
	{
		*Visited = Count;
	}
	return bFound;
}

FBox AMaxNavigationData::GetBounds() const
{
	const auto View = Read();
	FBox Result = Super::GetBounds();
	if (View && View->Bounds.IsValid)
	{
		Result += View->Bounds;
	}
	return Result;
}

bool AMaxNavigationData::Ray(const ANavigationData* Data, const FVector& A, const FVector& B, FVector& Hit,
                             FNavigationRaycastAdditionalResults* Extra, FSharedConstNavQueryFilter Filter, const UObject* Querier)
{
	const auto* Self = CastChecked<AMaxNavigationData>(Data);
	TSharedPtr<const FMaxNavTraversalData> Modifiers;
	const auto View = Self->Read(&Modifiers);
	if (!View || View->Resolve(A).Mode == EMaxRouteMode::Recast)
	{
		return NavMeshRaycast(Data, A, B, Hit, Extra, Filter, Querier);
	}
	const FMaxGraphQueryFilter Limit(*Modifiers, Filter);
	const bool Blocked = Limit.Blocked(A, B, true);
	Hit = Blocked ? A : B;
	return Blocked;
}

void AMaxNavigationData::BatchRaycast(TArray<FNavigationRaycastWork>& Workload, FSharedConstNavQueryFilter QueryFilter, const UObject* Querier) const
{
	for (auto& Work : Workload)
	{
		FVector Pos;
		Work.bDidHit = Ray(this, Work.RayStart, Work.RayEnd, Pos, nullptr, QueryFilter, Querier);
		Work.HitLocation = FNavLocation(Pos);
		Work.bIsRayEndInCorridor = !Work.bDidHit;
	}
}

FNavLocation AMaxNavigationData::GetRandomPoint(FSharedConstNavQueryFilter Filter, const UObject* Querier) const
{
	TSharedPtr<const FMaxNavTraversalData> Modifiers;
	const auto View = Read(&Modifiers);
	if (!View || View->Positions.IsEmpty() || View->DefaultPolicy.Mode == EMaxRouteMode::Recast)
	{
		return Super::GetRandomPoint(Filter, Querier);
	}
	const FMaxGraphQueryFilter Limit(*Modifiers, Filter);
	int32 Count = 0;
	FNavLocation Result;
	for (int32 I = 0; I < View->Positions.Num(); ++I)
	{
		const FVector P = View->Positions[I];
		if (View->Resolve(P).Mode != EMaxRouteMode::Recast && !Limit.Blocked(P, P, false) && !FMath::RandHelper(++Count))
		{
			Result = FNavLocation(P, I + 1);
		}
	}
	return Result;
}

bool AMaxNavigationData::GetRandomReachablePointInRadius(const FVector& Origin, float Radius, FNavLocation& OutResult, FSharedConstNavQueryFilter Filter, const UObject* Querier) const
{
	TSharedPtr<const FMaxNavTraversalData> Modifiers;
	const auto View = Read(&Modifiers);
	if (!View || View->Resolve(Origin).Mode == EMaxRouteMode::Recast)
	{
		return Super::GetRandomReachablePointInRadius(Origin, Radius, OutResult, Filter, Querier);
	}
	FPathFindingQueryData Request(Querier, Origin, Origin, Filter);
	FMaxNavConstraints Constraints;
	TSet<int32> Denied;
	if (IsInGameThread())
	{
		View->DeniedLinks(Querier, Denied);
		Constraints.DeniedLinks = &Denied;
	}
	TSharedPtr<const TArray<FSphere>, ESPMode::ThreadSafe> Hazards;
	{
		FReadScopeLock Guard(GraphLock);
		Hazards = ActiveHazards;
	}
	if (Hazards)
	{
		Constraints.Hazards = MakeArrayView(*Hazards);
	}
	const auto Reachable = View->Reachable(Request, Constraints, IsInGameThread() ? GetWorld() : nullptr, *Modifiers);
	const FMaxGraphQueryFilter Limit(*Modifiers, Filter);
	int32 Count = 0;
	for (int32 I = 0; I < View->Positions.Num(); ++I)
	{
		if (Reachable[I] && FVector::DistSquared(Origin, View->Positions[I]) <= FMath::Square(Radius) &&
		    View->Resolve(View->Positions[I]).Mode != EMaxRouteMode::Recast &&
		    !Limit.Blocked(View->Positions[I], View->Positions[I], false) && !FMath::RandHelper(++Count))
		{
			OutResult = FNavLocation(View->Positions[I], I + 1);
		}
	}
	return Count > 0;
}

bool AMaxNavigationData::GetRandomPointInNavigableRadius(const FVector& Origin, float Radius, FNavLocation& OutResult, FSharedConstNavQueryFilter Filter, const UObject* Querier) const
{
	TSharedPtr<const FMaxNavTraversalData> Modifiers;
	const auto View = Read(&Modifiers);
	if (!View || View->Resolve(Origin).Mode == EMaxRouteMode::Recast)
	{
		return Super::GetRandomPointInNavigableRadius(Origin, Radius, OutResult, Filter, Querier);
	}
	const FMaxGraphQueryFilter Limit(*Modifiers, Filter);
	int32 Count = 0;
	for (int32 I = 0; I < View->Positions.Num(); ++I)
	{
		if (FVector::DistSquared(Origin, View->Positions[I]) <= FMath::Square(Radius) &&
		    View->Resolve(View->Positions[I]).Mode != EMaxRouteMode::Recast && !Limit.Blocked(View->Positions[I], View->Positions[I], false) && !FMath::RandHelper(++Count))
		{
			OutResult = FNavLocation(View->Positions[I], I + 1);
		}
	}
	return Count > 0;
}

bool AMaxNavigationData::ProjectPoint(const FVector& Point, FNavLocation& OutLocation, const FVector& Extent, FSharedConstNavQueryFilter Filter, const UObject* Querier) const
{
	TSharedPtr<const FMaxNavTraversalData> Modifiers;
	const auto View = Read(&Modifiers);
	const auto Policy = View ? View->Resolve(Point) : FMaxNavPolicy{};
	auto Surface = [&]()
	{ return Super::ProjectPoint(Point, OutLocation, Extent, Filter, Querier); };
	if (!View || Policy.Mode == EMaxRouteMode::Recast)
	{
		return Surface();
	}
	const bool Hybrid = Policy.Mode == EMaxRouteMode::Hybrid;
	if (Hybrid && Policy.Priority == EMaxRoutePriority::RecastFirst && Surface())
	{
		return true;
	}
	const int32 Index = View->Closest(Point, Extent);
	const FMaxGraphQueryFilter Limit(*Modifiers, Filter);
	if (Index < 0 || Limit.Blocked(View->Positions[Index], View->Positions[Index], false))
	{
		return Hybrid && Policy.Priority != EMaxRoutePriority::RecastFirst && Surface();
	}
	OutLocation = FNavLocation(View->Positions[Index], Index + 1);
	return true;
}

void AMaxNavigationData::BatchProjectPoints(TArray<FNavigationProjectionWork>& Workload, const FVector& Extent, FSharedConstNavQueryFilter Filter, const UObject* Querier) const
{
	for (auto& W : Workload)
	{
		W.bResult = W.bIsValid && ProjectPoint(W.Point, W.OutLocation, Extent, Filter, Querier);
	}
}

void AMaxNavigationData::BatchProjectPoints(TArray<FNavigationProjectionWork>& Workload, FSharedConstNavQueryFilter Filter, const UObject* Querier) const
{
	for (auto& W : Workload)
	{
		W.bResult = W.bIsValid && W.ProjectionLimit.IsValid && ProjectPoint(W.ProjectionLimit.GetCenter(), W.OutLocation, W.ProjectionLimit.GetExtent(), Filter, Querier);
	}
}

ENavigationQueryResult::Type AMaxNavigationData::CalcPathCost(const FVector& PathStart, const FVector& PathEnd, FVector::FReal& OutPathCost, FSharedConstNavQueryFilter QueryFilter, const UObject* Querier) const
{
	double Length;
	return CalcPathLengthAndCost(PathStart, PathEnd, Length, OutPathCost, QueryFilter, Querier);
}

ENavigationQueryResult::Type AMaxNavigationData::CalcPathLength(const FVector& PathStart, const FVector& PathEnd, FVector::FReal& OutPathLength, FSharedConstNavQueryFilter QueryFilter, const UObject* Querier) const
{
	double Cost;
	return CalcPathLengthAndCost(PathStart, PathEnd, OutPathLength, Cost, QueryFilter, Querier);
}

ENavigationQueryResult::Type AMaxNavigationData::CalcPathLengthAndCost(const FVector& PathStart, const FVector& PathEnd, FVector::FReal& OutPathLength, FVector::FReal& OutPathCost, FSharedConstNavQueryFilter QueryFilter, const UObject* Querier) const
{

	FPathFindingQuery Q(Querier, *this, PathStart, PathEnd, QueryFilter);
	Q.SetAllowPartialPaths(false);
	const auto Result = Search(GetConfig(), Q);
	OutPathLength = Result.Path ? Result.Path->GetLength() : 0.;
	OutPathCost = Result.Path ? Result.Path->GetCost() : 0.;
	return Result.Result;
}

bool AMaxNavigationData::DoesNodeContainLocation(NavNodeRef NodeRef, const FVector& WorldSpaceLocation) const
{
	TSharedPtr<const FMaxNavTraversalData> Modifiers;
	const auto View = Read(&Modifiers);
	if (View && NodeRef > 0 && NodeRef <= NavNodeRef(View->Positions.Num()))
	{
		return View->Positions[NodeRef - 1].Equals(WorldSpaceLocation, 1.);
	}
	return Super::DoesNodeContainLocation(NodeRef, WorldSpaceLocation);
}
