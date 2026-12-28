#pragma once

#include "NavigationSystem.h"
#include "Engine/World.h"
#include "MaxNavigationSystem.generated.h"

class UMaxNavigationSourceData;
class UNavigationPath;

/** Per-world opt-in. Leaves the engine defaults, disabled worlds and custom providers untouched. */
UCLASS()
class MAXNAVIGATION_API UMaxNavigationSystem : public UNavigationSystemV1
{
	GENERATED_BODY()

public:
	/** Install a transient configuration only before engine navigation initialization. */
	static void Prepare(UWorld* World, const UWorld::InitializationValues Options);

	/** Does this agent need any Recast tiles in this world? INDEX_NONE examines all agents. */
	static bool UsesSurface(const UWorld& World, int32 AgentIndex);

	/** Apply the engine configuration first, then opt in compatible agent profiles on this instance. */
	virtual void Configure(const UNavigationSystemConfig& Config) override;

	/** A waypoint graph is useful even in worlds with no NavMeshBoundsVolume. */
	virtual bool IsThereAnywhereToBuildNavigation() const override;

	/** The engine crowd manager requires a polygon corridor. */
	virtual void CreateCrowdManager() override;

	/** Filter waypoint-only regions from the Recast generation bounds of the matching profile. */
	virtual int GetNavigationBoundsForNavData(const ANavigationData& Data, TArray<FBox>& Out, ULevel* Level = nullptr) const override;

	/** Inspect the graph without creating data or requesting a route. */
	UFUNCTION(BlueprintPure, Category = "Navigation", meta = (WorldContext = "Context"))
	static UMaxNavigationSourceData* GetLevelGraph(const UObject* Context);

	/** Inspect an existing path without issuing a second search. */
	UFUNCTION(BlueprintPure, Category = "Navigation")
	static void DescribePath(UNavigationPath* Path, bool& bUsedRecast, bool& bFallback);

	/** Check the graph view of live area modifiers, including scripted exclusions. */
	UFUNCTION(BlueprintPure, Category = "Navigation", meta = (WorldContext = "Context"))
	static bool IsRouteBlocked(const UObject* Context, FVector Start, FVector End);
};
