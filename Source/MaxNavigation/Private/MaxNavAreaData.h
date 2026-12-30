#pragma once

#include "AI/NavigationModifier.h"
#include "AI/Navigation/NavQueryFilter.h"
#include "NavMesh/RecastNavMesh.h"

class AMaxNavigationData;
struct FMaxNavGraph;

/** Resolved on the game thread. No class lookup or instance delegate can run on a worker. */
struct FMaxNavAreaData
{
	FAreaNavModifier Shape;
	FBox SourceBounds;
	FName Owner;
	int32 Id;
	int32 Replace;
	uint16 Flags;
	bool bHard;

	/** The source sphere defines clearance for the path itself, including height. */
	bool bCenterlineSphere = false;

	/** Clip the lifted segment against the area, expanding physical footprints by agent radius. */
	bool Clip(FVector A, FVector B, double Radius, double& Entry, double& Exit) const;
};

/** A disjoint part of a segment, measured from its canonical lower-index endpoint. */
struct FMaxAreaInterval
{
	double Start;
	double End;
	int32 Id;
	uint16 Flags;
	FName Owner;

	bool operator==(const FMaxAreaInterval&) const = default;
};

/** Unspecified sections retain the base area of the directed edge. */
using FMaxIntervals = TArray<FMaxAreaInterval, TInlineAllocator<2>>;

/** Immutable query state published independently of graph topology, for one agent profile. */
struct FMaxNavTraversalData
{
	/** Only modified segments need storage. A replacement can depend on a smart link's base area. */
	struct FPage
	{
		TMap<int32, FMaxIntervals> Default;
		TMap<FIntPoint, FMaxIntervals> Replacements;
	};

	static constexpr int32 PageSize = 64;
	TArray<TSharedPtr<const FPage>> Pages;

	/** Resolved shapes support arbitrary endpoint connectors, point projections and raycasts. */
	TArray<FMaxNavAreaData> Areas;
	double Radius = 0.;
	double Lift = 0.;
	uint16 DefaultFlags = 1;
	FSharedConstNavQueryFilter DefaultFilter;

	/** Refresh only affected sources. Return bounds of actual changes, in world coordinates. */
	void Gather(AMaxNavigationData& Data, const FBox& Bounds, TConstArrayView<FBox> Dirty, const FMaxNavTraversalData* Old, TArray<FBox>& Changes);

	/** Compile changed pages, sharing untouched pages with older queries. Boxes are in world coordinates. */
	void Compile(const FMaxNavGraph& Graph, const FMaxNavTraversalData* Old = nullptr, TConstArrayView<FBox> Changes = {});

	/** Look up the prepared intervals of a graph segment without geometry tests or locking. */
	const FMaxIntervals* Find(int32 Segment, int32 Base) const;

	/** Convert changed world bounds to the foot-space envelope of affected segments. */
	FBox FootBounds(const FBox& Box) const
	{
		return Box.ExpandBy(FVector(Radius, Radius, 0.)).ShiftBy(FVector(0., 0., -Lift));
	}
};

/** Evaluate the same UE query filter on precompiled edges and transient world-space segments. */
class FMaxGraphQueryFilter
{
public:
	explicit FMaxGraphQueryFilter(const FMaxNavTraversalData& Data, const FSharedConstNavQueryFilter& Custom = nullptr);

	/** Transient geometry only. Escape applies to the first connector of a trapped agent. */
	bool Blocked(FVector A, FVector B, bool bLeaving = false, double* OutCost = nullptr, FName* Blocker = nullptr, int32 BaseArea = RECAST_DEFAULT_AREA, uint16 BaseFlags = 0, bool bLink = false) const;

	/** Traverse a canonical segment in either direction. No modifier clipping is performed here. */
	bool BlockedEdge(int32 Segment, bool bReverse, double Length, double& OutCost, FName* Blocker, int32 BaseArea, uint16 Flags, bool bLink) const;

protected:
	const FMaxNavTraversalData& Areas;
	const FNavigationQueryFilter* Filter = nullptr;
	double MinimumCost = 1.;

private:
	/** Integrate in travel order, charging the entry fee only when entering a different area. */
	bool EvaluateIntervals(const FMaxIntervals* Intervals, bool bReverse, double Length, double* OutCost, FName* Blocker, int32 BaseArea, uint16 Flags, bool bLink) const;

	float TravelCosts[RECAST_MAX_AREAS];
	float EntryCosts[RECAST_MAX_AREAS];
	uint16 Include = 0xffff;
	uint16 Exclude = 0;
};
