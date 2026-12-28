#pragma once

#include "Engine/DeveloperSettings.h"
#include "MaxNavLevel.h"
#include "MaxNavProjectSettings.generated.h"

/** Project-wide graph authoring and path attachment rules. Import never changes these defaults. */
UCLASS(BlueprintType, Config = Game, DefaultConfig, meta = (DisplayName = "Navigation"))

class MAXNAVIGATION_API UMaxNavProjectSettings : public UDeveloperSettings
{
	GENERATED_BODY()

public:
	/** Project defaults. A map or a volume may override either property independently. */
	UPROPERTY(EditAnywhere, Config, Category = "Routing")
	EMaxRouteMode Mode = EMaxRouteMode::Waypoints;

	UPROPERTY(EditAnywhere, Config, Category = "Routing")
	EMaxRoutePriority Priority = EMaxRoutePriority::WaypointsFirst;

	/** Optional native provider for participating profiles. Blank keeps AMaxNavigationData. */
	UPROPERTY(EditAnywhere, Config, Category = "Classes")
	TSoftClassPtr<class AMaxNavigationData> NavigationDataClass;

	/** Optional project-specific level metadata, used on first authoring. */
	UPROPERTY(EditAnywhere, Config, Category = "Classes")
	TSoftClassPtr<UMaxNavigationSourceData> SourceClass;

	/** Editor fallback for newly placed points, never changes existing instances. */
	UPROPERTY(EditAnywhere, Config, Category = "Classes")
	TSoftClassPtr<UMaxNavPointBase> PointClass;

	UPROPERTY(EditAnywhere, Config, Category = "Classes")
	TSoftClassPtr<AMaxNavWaypointBase> WaypointClass;

	/** Keep navigation independent of imported data. */
	virtual FName GetCategoryName() const override
	{
		return TEXT("Plugins");
	}

	/** Maximum distance to a neighbour. Zero considers all candidates in eligible volumes. */
	UPROPERTY(EditAnywhere, Config, Category = "Links", meta = (ClampMin = "0", Units = "cm"))
	float MaxLinkDistance = 1200.f;

	/** Closest reachable destinations per point, including unaffected links. Zero disables the limit. */
	UPROPERTY(EditAnywhere, Config, Category = "Links", meta = (ClampMin = "0"))
	int32 MaxOutgoingLinks = 8;

	/** Do not place duplicate points or auto-connect coincident anchors. */
	UPROPERTY(EditAnywhere, Config, Category = "Links", meta = (ClampMin = "0.1", Units = "cm"))
	float MinPointDistance = 1.f;

	/** Prune near-collinear shortcuts only when the closer node connects to the farther one. */
	UPROPERTY(EditAnywhere, Config, Category = "Links", meta = (ClampMin = "0", ClampMax = "90"))
	float PruneAngle = 5.f;

	/** Only connect points in the same volume or directly connected volumes. */
	UPROPERTY(EditAnywhere, Config, Category = "Links")
	bool bUseVolumeExits = true;

	/** Rebuild incident links once a drag or numeric position edit is committed. */
	UPROPERTY(EditAnywhere, Config, Category = "Links")
	bool bRecalculateAfterMove = true;

	/** Radius of the walking test capsule. */
	UPROPERTY(EditAnywhere, Config, Category = "Clearance", meta = (ClampMin = "1", Units = "cm"))
	float CapsuleRadius = 31.f;

	/** Half height including the rounded ends. At least the capsule radius. */
	UPROPERTY(EditAnywhere, Config, Category = "Clearance", meta = (ClampMin = "1", Units = "cm"))
	float CapsuleHalfHeight = 97.5f;

	/** Vertical clearance under the walking capsule. */
	UPROPERTY(EditAnywhere, Config, Category = "Clearance", meta = (ClampMin = "0", Units = "cm"))
	float FloorClearance = 1.5f;

	/** Height of the visibility and horizontal clearance probes. */
	UPROPERTY(EditAnywhere, Config, Category = "Clearance", meta = (ClampMin = "1", Units = "cm"))
	float ProbeHeight = 50.f;

	/** Sphere radius for flat links and runtime path shortcuts. */
	UPROPERTY(EditAnywhere, Config, Category = "Clearance", meta = (ClampMin = "1", Units = "cm"))
	float ProbeRadius = 30.f;

	/** Use the flat link test below this height difference. */
	UPROPERTY(EditAnywhere, Config, Category = "Clearance", meta = (ClampMin = "0", Units = "cm"))
	float FlatTolerance = 5.f;

	/** Maximum step up. */
	UPROPERTY(EditAnywhere, Config, Category = "Walking", meta = (ClampMin = "1", Units = "cm"))
	float StepHeight = 45.f;

	/** Allowed distance from a marker to the floor. */
	UPROPERTY(EditAnywhere, Config, Category = "Walking", meta = (ClampMin = "1", Units = "cm"))
	float FloorTolerance = 70.f;

	/** Minimum upward component of a walkable floor normal. */
	UPROPERTY(EditAnywhere, Config, Category = "Walking", meta = (ClampMin = "0", ClampMax = "1"))
	float FloorNormalZ = 0.71f;

	/** Reject downward steps of this height or more. */
	UPROPERTY(EditAnywhere, Config, Category = "Walking", meta = (ClampMin = "1", Units = "cm"))
	float MaxDrop = 500.f;

	/** Travel distance per iteration in the walk test budget. */
	UPROPERTY(EditAnywhere, Config, Category = "Walking", meta = (ClampMin = "1", Units = "cm"))
	float SampleDistance = 10.f;

	/** Seconds per simulated step. */
	UPROPERTY(EditAnywhere, Config, Category = "Walking", meta = (ClampMin = "0.001", ClampMax = "0.2"))
	float TimeStep = 0.03809524f;

	/** Ground speed in centimetres per second. */
	UPROPERTY(EditAnywhere, Config, Category = "Walking", meta = (ClampMin = "1"))
	float WalkSpeed = 525.f;

	/** Horizontal speed while falling in centimetres per second. */
	UPROPERTY(EditAnywhere, Config, Category = "Walking", meta = (ClampMin = "0"))
	float FallSpeed = 10.f;

	/** Downward acceleration in centimetres per second squared. */
	UPROPERTY(EditAnywhere, Config, Category = "Walking", meta = (ClampMin = "1"))
	float Gravity = 2000.f;

	/** Stop the probe when one step travels less than this distance. */
	UPROPERTY(EditAnywhere, Config, Category = "Walking", meta = (ClampMin = "0", Units = "cm"))
	float MinProgress = 2.f;

	/** Minimum ground search distance below a step. */
	UPROPERTY(EditAnywhere, Config, Category = "Walking", meta = (ClampMin = "0", Units = "cm"))
	float MinFloorProbe = 4.f;

	/** Maximum distance between a destination and the nearest reachable point. */
	UPROPERTY(EditAnywhere, Config, Category = "Anchoring", meta = (ClampMin = "1", Units = "cm"))
	float GoalSearchRadius = 500.f;

	/** Nearest point search radius outside volumes. */
	UPROPERTY(EditAnywhere, Config, Category = "Anchoring", meta = (ClampMin = "1", Units = "cm"))
	float FallbackSearchRadius = 1200.f;

	/** Height tolerance outside volumes. */
	UPROPERTY(EditAnywhere, Config, Category = "Anchoring", meta = (ClampMin = "1", Units = "cm"))
	float FallbackHeight = 125.f;

	/** Extra clearance at the start of the approach to a waypoint. */
	UPROPERTY(EditAnywhere, Config, Category = "Anchoring", meta = (ClampMin = "0", Units = "cm"))
	float StartProbeLift = 30.f;

	/** Distance at which overlays disappear in perspective views. Zero shows the whole level. */
	UPROPERTY(EditAnywhere, Config, Category = "Viewport", meta = (ClampMin = "0", Units = "cm"))
	float DrawDistance = 3000.f;

	/** Radius of the point proxy. */
	UPROPERTY(EditAnywhere, Config, Category = "Viewport", meta = (ClampMin = "2", ClampMax = "60", Units = "cm"))
	float MarkerRadius = 11.f;
};
