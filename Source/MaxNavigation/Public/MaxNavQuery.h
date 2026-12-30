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

/** Requests and immediate results are game-thread objects. All locations are world-space feet in cm. */
struct MAXNAVIGATION_API FMaxNavRequest
{
	FVector Start;
	FVector Goal;
	FName Exact;
	double Tolerance = 5.;
	int32 AgentIndex = 0;
	bool bAllowPartial = false;
	const UObject* Owner = nullptr;
	uint32 MoveId = 0;
	FSharedConstNavQueryFilter Filter = nullptr;
	FName Deferred;
	TConstArrayView<FSphere> Hazards;
	const TSet<int32>* DeniedLinks = nullptr;
	double CostLimit = TNumericLimits<double>::Max();
};

/** A contiguous range of waypoints or polygons within one route, indexed by the returned path points. */
struct MAXNAVIGATION_API FMaxNavRouteSegment
{
	int32 First = 0;
	int32 Last = 0;
	bool bRecast = false;
};

/** Preserve custom link identities when a route contains more than one provider. */
struct MAXNAVIGATION_API FMaxNavResult
{
	TArray<FNavPathPoint> Points;
	TArray<double> CumulativeCosts;
	FMaxRouteInfo Info;
	double Cost = 0.;
	bool bComplete = false;
	bool bUsedRecast = false;
	bool bFallback = false;

	/** Exact input retained across projection, partial path acceptance and handoffs. */
	FVector RequestedGoal = FVector::ZeroVector;
	double AcceptanceRadius = 0.;
	TArray<FMaxNavRouteSegment> Segments;

	/** Only a complete, single-surface route can transfer its polygon corridor to Detour. */
	FNavPathSharedPtr SurfacePath;

	/** Convert into a path for a controller. Call on the game thread once, after accepting this result. */
	FNavPathSharedPtr TakePath();

	/** A partial prefix never satisfies the original request. */
	bool Reached(const FMaxNavRequest& Request) const;
};

/** Optional provider hook. Implement for a project-specific graph or surface query on the game thread. */
class MAXNAVIGATION_API IMaxNavPathProvider
{
public:
	virtual ~IMaxNavPathProvider() = default;

	/** A provider must retain the request goal, respect directed links and indicate partial paths. */
	virtual FMaxNavResult Search(const FMaxNavRequest& Request) const = 0;

	/** Project a handoff onto this surface. A provider with no projection cannot accept a handoff. */
	virtual bool ProjectFloor(const FVector& In, FVector& Out) const
	{
		return false;
	}
};

/** Game adapters supply exact anchoring, dynamic hazards and any additional segment veto. */
class MAXNAVIGATION_API FMaxNavRoutePlanner
{
public:
	using FSearch = TFunction<FMaxNavResult(const FMaxNavRequest&)>;
	using FBlocked = TFunction<bool(FVector, FVector, bool)>;

	/** Resolve project, map and highest priority containing volume at the feet. */
	static FMaxNavPolicy Resolve(const UWorld& World, const FVector& Feet, int32 AgentIndex = 0);

	/** Search the configured provider first. A valid fallback must obey the same hard restrictions. */
	static FMaxNavResult Select(const FMaxNavPolicy& Policy, const FMaxNavRequest& Query, const FSearch& Graph, const FSearch& Mesh);

	/** Choose a complete path, including graph/surface handoffs when necessary. */
	static FMaxNavResult Find(UWorld& World, const FMaxNavRequest& Query, FSearch Graph = {}, FBlocked Blocked = {}, FSearch SurfaceProvider = {}, TFunction<bool(const FVector&, FVector&)> ProjectFloor = {});

	/** Accept a project provider without requiring a subclass of the level or navigation system. */
	static FMaxNavResult FindWithProviders(UWorld& World, const FMaxNavRequest& Query, const IMaxNavPathProvider& Graph, const IMaxNavPathProvider& Mesh, FBlocked Blocked = {});

	/** Regenerate safe handoffs. Preserve explicit edits and reject vertically ambiguous candidates. */
	static int32 BuildTransitions(UMaxNavigationSourceData& Level);

private:
	friend class AMaxNavigationData;

	/** Only the registered graph may reuse traversal checks. Custom provider output needs validation. */
	static FMaxNavResult FindInternal(UWorld& World, const FMaxNavRequest& Query, FSearch Graph, bool bNativeGraph, FBlocked Blocked = {}, FSearch SurfaceProvider = {}, TFunction<bool(const FVector&, FVector&)> ProjectFloor = {});
};
