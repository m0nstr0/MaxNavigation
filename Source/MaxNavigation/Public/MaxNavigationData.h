#pragma once

#include "NavMesh/RecastNavMesh.h"
#include "MaxNavQuery.h"
#include "MaxNavigationData.generated.h"

struct FMaxNavGraph;
struct FMaxNavTraversalData;

/** Path owned by UE. A graph path intentionally has no simulated polygon corridor. */
struct MAXNAVIGATION_API FMaxNavigationPath : FNavigationPath
{
	static const FNavPathType Type;

	FMaxNavigationPath()
	{
		PathType = Type;
	}

	/** Named goal and retry hint persist when UE recalculates this same path. */
	FName Exact;
	FName Deferred;
	uint32 MoveId = 0;
	FMaxRouteInfo Info;
	TArray<double> CumulativeCosts;
	double Cost = 0.;
	bool bUsedRecast = false;
	bool bFallback = false;
	virtual FVector::FReal GetCostFromIndex(int32 Index) const override;
	virtual FVector::FReal GetCostFromNode(NavNodeRef Node) const override;

	/** Advance only when a follower commits to a segment. */
	int32 FirstRemainingSegment = 0;
};

/** Single registered provider per agent. The level is authoritative for authored point data. */
UCLASS(NotPlaceable)
class MAXNAVIGATION_API AMaxNavigationData : public ARecastNavMesh
{
	GENERATED_BODY()
public:
	AMaxNavigationData(const FObjectInitializer& Init);

	/** Publish the initial graph after UE has selected this provider for the agent. */
	virtual void OnRegistered() override;

	/** Append the visible graph once and republish cross-level seams. */
	virtual void OnStreamingLevelAdded(ULevel* Level, UWorld* World) override;

	/** Drop the fragment and invalidate affected graph paths before the level is released. */
	virtual void OnStreamingLevelRemoved(ULevel* Level, UWorld* World) override;

	/** Use the native generator only for profiles requiring surface coverage. */
	virtual FRecastNavMeshGenerator* CreateGeneratorInstance() override;

	/** Reevaluate the required generator when authoring changes the routing mode. */
	virtual void RebuildAll() override;

	/** A graph with no surface has no missing tiles. */
	virtual bool NeedsRebuild() const override;

	/** React to area modifiers in the same update as the native navigation octree. */
	virtual void RebuildDirtyAreas(const TArray<FNavigationDirtyArea>& DirtyAreas) override;

	/** Publish a new immutable graph after an edit or an area change. */
	void RefreshGraph(bool bForce = false);
	static AMaxNavigationData* ForAgent(UWorld* World, int32 AgentIndex = INDEX_NONE);
	bool IsBlocked(FVector Start, FVector End, bool bLeaving, FSharedConstNavQueryFilter Filter = nullptr) const;
	void ForEachArea(TFunctionRef<void(const FBox&, bool)> Visitor) const;

	/** Direct call into the engine implementation, avoiding recursive hybrid dispatch. */
	static FPathFindingResult SearchSurface(const FNavAgentProperties& Agent, const FPathFindingQuery& Query);

	/** UE dispatch for regular and hierarchical queries. Worker searches pin the published snapshot. */
	static FPathFindingResult Search(const FNavAgentProperties& Agent, const FPathFindingQuery& Query);

	/** Return true only when the requested destination was reached. */
	static bool Test(const FNavAgentProperties& Agent, const FPathFindingQuery& Query, int32* Visited);

	/** Test the direct segment against the local provider. This does not plan a detour. */
	static bool Ray(const ANavigationData* Data, const FVector& A, const FVector& B, FVector& Hit, FNavigationRaycastAdditionalResults* Extra, FSharedConstNavQueryFilter Filter, const UObject* Querier);

	/** Include graph anchors in the navigation bounds even when no surface tiles exist. */
	virtual FBox GetBounds() const override;

	/** Test direct segments using the matching provider for each origin. */
	virtual void BatchRaycast(TArray<FNavigationRaycastWork>& Workload, FSharedConstNavQueryFilter QueryFilter, const UObject* Querier = nullptr) const override;

	/** Sample a traversable node or use native sampling on surface-only maps. */
	virtual FNavLocation GetRandomPoint(FSharedConstNavQueryFilter Filter = nullptr, const UObject* Querier = nullptr) const override;

	/** Use the directed flood from the start anchor to exclude unreachable nodes. */
	virtual bool GetRandomReachablePointInRadius(const FVector& Origin, float Radius, FNavLocation& OutResult, FSharedConstNavQueryFilter Filter = nullptr, const UObject* Querier = nullptr) const override;

	/** Sample enabled points inside the radius without testing connectivity. */
	virtual bool GetRandomPointInNavigableRadius(const FVector& Origin, float Radius, FNavLocation& OutResult, FSharedConstNavQueryFilter Filter = nullptr, const UObject* Querier = nullptr) const override;

	/** Project onto a floor anchor or Recast according to the local policy. */
	virtual bool ProjectPoint(const FVector& Point, FNavLocation& OutLocation, const FVector& Extent, FSharedConstNavQueryFilter Filter = nullptr, const UObject* Querier = nullptr) const override;

	/** Project all inputs using the common search extent. */
	virtual void BatchProjectPoints(TArray<FNavigationProjectionWork>& Workload, const FVector& Extent, FSharedConstNavQueryFilter Filter = nullptr, const UObject* Querier = nullptr) const override;

	/** Project each input using its own search box. */
	virtual void BatchProjectPoints(TArray<FNavigationProjectionWork>& Workload, FSharedConstNavQueryFilter Filter = nullptr, const UObject* Querier = nullptr) const override;

	/** Evaluate route cost with the caller’s query filter. */
	virtual ENavigationQueryResult::Type CalcPathCost(const FVector& PathStart, const FVector& PathEnd, FVector::FReal& OutPathCost, FSharedConstNavQueryFilter QueryFilter = nullptr, const UObject* Querier = nullptr) const override;

	/** Measure the path length in centimetres. */
	virtual ENavigationQueryResult::Type CalcPathLength(const FVector& PathStart, const FVector& PathEnd, FVector::FReal& OutPathLength, FSharedConstNavQueryFilter QueryFilter = nullptr, const UObject* Querier = nullptr) const override;

	/** Calculate both metrics from one complete route. */
	virtual ENavigationQueryResult::Type CalcPathLengthAndCost(const FVector& PathStart, const FVector& PathEnd, FVector::FReal& OutPathLength, FVector::FReal& OutPathCost, FSharedConstNavQueryFilter QueryFilter = nullptr, const UObject* Querier = nullptr) const override;

	/** Handle one-based graph references locally and forward polygon references to Recast. */
	virtual bool DoesNodeContainLocation(NavNodeRef NodeRef, const FVector& WorldSpaceLocation) const override;

	/** Stable name for graph nodes only. Polygon references are never array indices. */
	FName GetPointAddress(NavNodeRef Ref) const;

	/** Collect reachable anchors in one directed traversal with the selected query filter. */
	void GetReachablePoints(FVector Feet, const UObject* Querier, FSharedConstNavQueryFilter Filter, TSet<FName>& Out) const;

	/** Replace temporary hazards independently of graph topology. */
	void UpdateHazards(TArray<FSphere> NewHazards);

	uint32 GetLinkRevision() const { return Revision; }

protected:
	/** Build extension data on the game thread. Workers only see the immutable result. */
	virtual TSharedPtr<const IMaxNavAnchors, ESPMode::ThreadSafe> BuildAnchorRules(TConstArrayView<TObjectPtr<UMaxNavPointBase>> Nodes, TArray<int32>& Groups) { return {}; }

private:
	friend struct FMaxNavGraph;
	friend struct FMaxNavBenchmark;
	/** A non-null visit counter selects a probe. Probes never publish or reset a path. */
	static FPathFindingResult RunQuery(const FNavAgentProperties& Agent, const FPathFindingQuery& Query, int32* TestVisited);
	uint32 Revision = 0;
	TSharedPtr<const TArray<FSphere>, ESPMode::ThreadSafe> ActiveHazards;

	/** Pin the current version for a query without keeping the publication lock during search. */
	TSharedPtr<const FMaxNavGraph, ESPMode::ThreadSafe> Read(TSharedPtr<const FMaxNavTraversalData>* OutAreas = nullptr) const;
	void Publish(bool bForce, TConstArrayView<FBox> Dirty);
	TSharedPtr<const FMaxNavTraversalData> AreaData;
	/** Only the game thread reads level objects. Worker queries pin immutable positions and edges. */
	TArray<TWeakObjectPtr<ULevel>> Fragments;
	bool bGraphOnly = false;
	mutable FRWLock GraphLock;
	TSharedPtr<const FMaxNavGraph, ESPMode::ThreadSafe> Published;
};
