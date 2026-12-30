#pragma once

#include "MaxNavQuery.h"
#include "MaxNavAreaData.h"

/** Immutable per-agent graph. Built on the game thread and shared by synchronous and worker searches. */
struct FMaxNavGraph
{
	struct FPortal
	{
		FVector Location;
		FName Address;
		FVector Floor;
		bool Enter;
		bool Leave;
	};

	/** Combine directional crossings on both synchronous and asynchronous queries. */
	static FMaxNavResult Compose(const FMaxNavRequest& Query, const FMaxNavPolicy& Policy, FMaxNavResult Direct,
	                             const TArray<FPortal>& Portals, const FMaxNavRoutePlanner::FSearch& Points,
	                             const FMaxNavRoutePlanner::FSearch& Surface);

	TArray<FPortal> Handoffs;

	struct FZone
	{
		FBox Box;
		EMaxRouteMode Mode;
		EMaxRoutePriority Priority;
		int32 Order;
	};

	FMaxNavPolicy DefaultPolicy;
	TArray<FZone> Zones;
	/** FGraphAStar uses the upper half of the reference range for reverse searches. */
	using FNodeRef = int32;
	struct FEdge
	{
		int32 To;
		int32 Link = INDEX_NONE;
		int32 AreaId = INDEX_NONE;
		uint16 Flags = 0;
		int32 Segment = INDEX_NONE;
	};

	TArray<TArray<FEdge>> Outgoing;
	TArray<TArray<FEdge>> Incoming;
	TArray<int32> Components;
	TArray<TBitArray<>> Reach;

	bool IsValidRef(int32 Ref) const { return Ref >= 0 && Ref < 2 * Positions.Num(); }
	int32 Index(int32 Ref) const { return Ref < Positions.Num() ? Ref : Ref - Positions.Num(); }
	const TArray<FEdge>& Edges(int32 Ref) const { return Ref < Positions.Num() ? Outgoing[Ref] : Incoming[Index(Ref)]; }
	int32 GetNeighbourCount(int32 Ref) const { return Edges(Ref).Num(); }
	int32 GetNeighbour(int32 Ref, int32 K) const { return Edges(Ref)[K].To + (Ref >= Positions.Num() ? Positions.Num() : 0); }
	void IndexConnections();
	bool CanReach(int32 From, int32 To) const
	{
		return Components.IsValidIndex(From) && Components.IsValidIndex(To) && Reach[Components[From]][Components[To]];
	}
	double Lift = 0.;
	TArray<FVector> Positions;
	/** One canonical segment for both directions and any parallel smart links. */
	struct FSegment
	{
		int32 A;
		int32 B;
		double Length;
	};

	/** Points serve nearest-anchor queries. Segment bounds also cover cells without an endpoint. */
	struct FCell
	{
		TArray<int32> Points;
		TArray<int32> Segments;
	};

	TArray<FSegment> Segments;
	TMap<FIntVector, FCell> Cells;

	/** Exceptionally long off-mesh links must not allocate an unbounded number of cells. */
	TArray<int32> LongSegments;

	/** Collect segments intersecting the probe-expanded dirty box in foot coordinates. */
	void CollectSegments(const FBox& Box, TSet<int32>& Out) const;

	TMap<FName, int32> Addresses;
	TMap<FIntPoint, FNavLinkId> Smart;
	TArray<FNavLinkId> LinkIds;
	TArray<TWeakObjectPtr<class UNavLinkCustomComponent>> LinkOwners;
	TArray<FName> Names;
	TArray<int32> Groups;
	TSharedPtr<const IMaxNavAnchors, ESPMode::ThreadSafe> Rules;
	double ProbeRadius = 0.;
	double StartLift = 0.;
	double FlatTolerance = 0.;
	bool bStreaming = false;
	FBox Bounds{ForceInit};
	double StartRadius = 0.;
	double GoalRadius = 0.;
	double Height = 0.;
	int32 AgentIndex = 0;
	bool bHasLinks = false;
	uint32 LinkSignature = 0;
	/** Detect edits to simple and smart links without rebuilding topology on ordinary obstacle changes. */
	static uint32 GetLinkSignature(UWorld& World, int32 Agent);

	void Build(UWorld& World, const UMaxNavigationSourceData* Source, int32 Agent,
	           TConstArrayView<TWeakObjectPtr<ULevel>> Fragments = {}, AMaxNavigationData* Provider = nullptr);
	void DeniedLinks(const UObject* Owner, TSet<int32>& Out) const;
	TBitArray<> Reachable(const FMaxNavRequest& Q, UWorld* World, const FMaxNavTraversalData& Areas) const;
	int32 Closest(FVector P, FVector Extent, FName Exact = NAME_None) const;
	FMaxNavResult Route(const FMaxNavRequest& Q, UWorld* CollisionWorld, const FMaxNavTraversalData& Areas, const FMaxNavRoutePlanner::FBlocked* Veto = nullptr) const;
	FMaxNavPolicy Resolve(FVector P) const;
	static FIntVector Cell(FVector P);
};
