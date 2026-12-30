#pragma once

#include "AI/NavigationModifier.h"
#include "AI/Navigation/NavQueryFilter.h"
#include "NavMesh/RecastNavMesh.h"

class AMaxNavigationData;
class FRecastQueryFilter;

/** Geometry collected on the game thread. Workers never resolve area classes, owners or instance delegates. */
struct FMaxNavAreaData
{
	struct FBinding
	{
		FBox SourceBounds;
		FName Owner;
		int32 Id;
		int32 Replace;
		uint16 Flags;
		bool bHard;
	};

	TArray<FAreaNavModifier> Areas;
	TArray<FBinding> Bindings;
	double Radius = 0.;
	double Lift = 0.;
	uint16 DefaultFlags = 1;
	bool bWeighted = false;
	FSharedConstNavQueryFilter DefaultFilter;

	/** Retain unaffected elements and query the UE octree for the dirty region only. */
	void Gather(AMaxNavigationData& Data, const FBox& Bounds, const FMaxNavAreaData* Old = nullptr, TConstArrayView<FVector> Points = {});

	/** Clip a segment against an agent-expanded world-space box, cylinder or convex footprint. */
	bool Clip(int32 Index, FVector A, FVector B, double& Entry, double& Exit) const;

	/** Memoize geometry only for ordinary graph edges in null-area worlds. Filters stay per request. */
	bool CrossesObstacle(FIntPoint Edge, FVector A, FVector B, FName* Owner) const;

private:
	struct FContact { FName Owner; bool bBlocked; };
	mutable FRWLock CacheLock;
	mutable TMap<FIntPoint, FContact> Contacts;
};

/** Per-request adapter. Standard Recast queries read the provider's filter directly. */
class FMaxGraphQueryFilter
{
public:
	explicit FMaxGraphQueryFilter(const FMaxNavAreaData& Data, const FSharedConstNavQueryFilter& Custom = nullptr);

	/** Return true for a forbidden interval. Otherwise integrate costs in traversal order. */
	bool Blocked(FVector A, FVector B, bool bLeaving = false, double* OutCost = nullptr, FName* Blocker = nullptr,
	             int32 BaseArea = RECAST_DEFAULT_AREA, uint16 BaseFlags = 0, bool bLink = false, FIntPoint Edge = FIntPoint(-1, -1)) const;

protected:
	const FMaxNavAreaData& Areas;
	const FNavigationQueryFilter* Filter = nullptr;
	double MinimumCost = 1.;

private:
	bool Price(int32 Id, uint16 Flags, double& Travel, double& Entry) const;

	const FRecastQueryFilter* Native = nullptr;
	// User filters can install any INavigationQueryFilterInterface. Never cast an unknown implementation.
	TArray<float> Overrides;
};
