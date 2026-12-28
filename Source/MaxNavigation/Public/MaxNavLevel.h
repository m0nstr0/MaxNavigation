#pragma once

#include "CoreMinimal.h"
#include "Engine/TargetPoint.h"
#include "AI/Navigation/NavAgentSelector.h"
#include "Engine/AssetUserData.h"
#include "GameFramework/WorldSettings.h"
#include "NavMesh/NavMeshBoundsVolume.h"
#include "NavigationData.h"
#include "MaxNavLevel.generated.h"

/** Select the provider in a project, map or 3D region. */
UENUM(BlueprintType)
enum class EMaxRouteMode : uint8
{
	Inherit,
	Waypoints,
	Recast,
	Hybrid
};

UENUM(BlueprintType)
enum class EMaxRoutePriority : uint8
{
	Inherit,
	WaypointsFirst,
	RecastFirst
};

/** Named targets can retain references from gameplay scripts. */
UCLASS(Blueprintable)
class MAXNAVIGATION_API AMaxNavWaypointBase : public ATargetPoint
{
	GENERATED_BODY()

public:
	/** Script identity, separate from the stable graph identity. */
	UPROPERTY(EditInstanceOnly, BlueprintReadOnly, Category = "Navigation")
	FName Address;
};

/** Persistent floor marker, in world centimetres. A subclass may supply level-specific metadata. */
UCLASS(BlueprintType, Blueprintable, EditInlineNew)
class MAXNAVIGATION_API UMaxNavPointBase : public UObject
{
	GENERATED_BODY()

public:
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Navigation")
	FGuid NodeId;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Point")
	FName Address;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Point", meta = (Units = "cm"))
	FVector Location = FVector::ZeroVector;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Point")
	FRotator Rotation = FRotator::ZeroRotator;

	/** Anonymous floor points may be deleted directly. Named actor targets cannot. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Point")
	bool bAIN = true;

	/** Ordered outgoing links. Creation does not imply a reverse edge. */
	UPROPERTY(BlueprintReadOnly, Category = "Navigation")
	TArray<TObjectPtr<UMaxNavPointBase>> Links;

	UPROPERTY()
	TObjectPtr<AMaxNavWaypointBase> Target;

	/** Called by the editor before its directional floor and clearance test. */
	UFUNCTION(BlueprintNativeEvent, Category = "Navigation")
	bool CanConnect(const UMaxNavPointBase* Other) const;

	/** Refresh optional game metadata after moving a point. */
	virtual void RefreshRegion(UWorld& World)
	{
	}

	/** Apply game metadata to a named target, or read it back when the target moved. */
	virtual void SynchronizeTarget(bool bRead)
	{
	}

	/** Lowest acceptable actor type when promoting an anonymous point to a persistent named target. */
	virtual UClass* WaypointBase() const
	{
		return AMaxNavWaypointBase::StaticClass();
	}

	/** Suggested prefix in the editor. */
	virtual FString RegionName() const
	{
		return TEXT("Local");
	}
};

/** Authored entry to a surface. Polygon handles are resolved for the current navmesh revision. */
USTRUCT(BlueprintType)
struct MAXNAVIGATION_API FMaxNavTransition
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, Category = "Transition")
	FGuid Point;

	UPROPERTY(EditAnywhere, Category = "Transition", meta = (MakeEditWidget = true))
	FVector Surface = FVector::ZeroVector;

	UPROPERTY(EditAnywhere, Category = "Transition")
	bool bEnterMesh = true;

	UPROPERTY(EditAnywhere, Category = "Transition")
	bool bLeaveMesh = true;

	UPROPERTY(VisibleAnywhere, Category = "Transition")
	bool bAutomatic = false;
};

/** Directed seam between independently saved levels. Unloaded or ambiguous endpoints disable the seam. */
USTRUCT(BlueprintType)
struct MAXNAVIGATION_API FMaxNavLevelLink
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, Category = "Link")
	FGuid From;

	UPROPERTY(EditAnywhere, Category = "Link")
	FGuid To;
};

/** Optional level storage. Projects without a graph can keep their existing world settings. */
UCLASS(BlueprintType)
class MAXNAVIGATION_API UMaxNavigationSourceData : public UAssetUserData
{
	GENERATED_BODY()

public:
	/** Read without modifying packages. The default lookup addresses the persistent level. */
	static UMaxNavigationSourceData* Find(const UWorld* World);
	static UMaxNavigationSourceData* FindOnLevel(ULevel* Level);

	/** Called only by explicit authoring or import operations. */
	static UMaxNavigationSourceData* Edit(ULevel& Level, UClass* SourceClass = nullptr);

	/** The owning level remains stable when Recast discards and rebuilds its data. */
	ULevel* GetLevel() const;
	virtual UWorld* GetWorld() const override;

	UPROPERTY(VisibleAnywhere, Category = "Max Navigation")
	int32 SchemaVersion = 2;

	/** Only selected stock Recast agents use this graph. Custom providers keep their own implementation. */
	UPROPERTY(EditAnywhere, Category = "Max Navigation")
	FNavAgentSelector GraphAgents;

	/** Prepare the persistent world even when all points belong to streamed levels. */
	UPROPERTY(EditAnywhere, Category = "Max Navigation")
	bool bIncludeStreamingLevels = false;

	/** Store cross-level edges on the persistent graph without hard references to sublevels. */
	UPROPERTY(EditAnywhere, Category = "Max Navigation", meta = (EditCondition = "bIncludeStreamingLevels"))
	TArray<FMaxNavLevelLink> LevelLinks;

	bool HasGraph() const
	{
		return bIncludeStreamingLevels || !NavigationPoints.IsEmpty();
	}

	UPROPERTY(Instanced, BlueprintReadOnly, Category = "Navigation")
	TArray<TObjectPtr<UMaxNavPointBase>> NavigationPoints;

	UPROPERTY(EditAnywhere, Category = "Max Navigation")
	EMaxRouteMode NavigationMode = EMaxRouteMode::Inherit;

	UPROPERTY(EditAnywhere, Category = "Max Navigation")
	EMaxRoutePriority HybridPriority = EMaxRoutePriority::Inherit;

	UPROPERTY(EditAnywhere, Category = "Max Navigation")
	TArray<FMaxNavTransition> Transitions;

	/** A project may process explicitly typed gameplay paths on the game thread. */
	virtual bool SearchSpecialPath(const FPathFindingQuery& Query, FPathFindingResult& Out)
	{
		return false;
	}

	/** Minimum data class required by the game. */
	virtual UClass* PointBase() const
	{
		return UMaxNavPointBase::StaticClass();
	}

	/** Resolve the designer choice, project default and safe level-specific fallback. */
	UClass* ResolvePointClass(UClass* Preferred = nullptr) const;

	/** Update related game actors after an editor transaction. */
	virtual void RefreshNavigationMetadata()
	{
	}
};

/** Override routing in a spatial region. Higher priority wins, then strictly nested bounds. */
UCLASS(Blueprintable)
class MAXNAVIGATION_API AMaxNavigationVolume : public ANavMeshBoundsVolume
{
	GENERATED_BODY()

public:
	AMaxNavigationVolume();

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Routing")
	EMaxRouteMode Mode = EMaxRouteMode::Inherit;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Routing")
	EMaxRoutePriority HybridPriority = EMaxRoutePriority::Inherit;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Routing")
	int32 VolumePriority = 0;
};
