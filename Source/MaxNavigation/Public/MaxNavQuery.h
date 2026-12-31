#pragma once

#include "MaxNavLevel.h"
#include "AI/Navigation/NavigationTypes.h"

/** Fully resolved policy for one floor position. */
struct MAXNAVIGATION_API FMaxNavPolicy
{
	EMaxRouteMode Mode = EMaxRouteMode::Waypoints;
	EMaxRoutePriority Priority = EMaxRoutePriority::WaypointsFirst;
	const AMaxNavigationVolume* Region = nullptr;
	bool bAmbiguous = false;

	/** Resolve the exact brush hierarchy on the game thread. */
	static FMaxNavPolicy Resolve(const UWorld& World, const FVector& Feet, int32 AgentIndex = 0);

	/** Rebuild automatic crossings without changing hand-authored transitions. */
	static int32 BuildTransitions(UMaxNavigationSourceData& Level);
};

/** Read-only endpoint preferences copied out of the level before worker queries. */
class MAXNAVIGATION_API IMaxNavAnchors
{
public:
	virtual ~IMaxNavAnchors() = default;

	/** Collect the groups allowed at a position. Empty allows any group. */
	virtual void GroupsAt(const FVector& Position, TSet<int32>& Out) const = 0;
};

/** Stable diagnostic data. A path stores its points only once, in FNavigationPath. */
struct MAXNAVIGATION_API FMaxRouteInfo
{
	FName Source;
	FName Destination;
	FName Barrier;

	/** Foot-space bounds of rejected edges. A partial path may end before a closed gate. */
	FBox RejectedBounds{ForceInit};
	int32 Visited = 0;
	bool bDanger = false;
};
