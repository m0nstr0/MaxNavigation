#pragma once

#include "MaxDirectedGraph.h"
#include "MaxNavQuery.h"
#include "MaxNavObstacles.h"

/** Immutable per-agent graph. Built on the game thread and shared by synchronous and worker searches. */
struct FMaxNavSnapshot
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
	FMaxAreaMask Mask;
	MaxAIN::FGraph Graph;
	TArray<FVector> Positions;
	TMap<FIntVector, TArray<int32>> Cells;
	TMap<FName, int32> Addresses;
	TMap<FIntPoint, FNavLinkId> Smart;
	FBox Bounds{ForceInit};
	double StartRadius = 0.;
	double GoalRadius = 0.;
	double Height = 0.;
	int32 AgentIndex = 0;
	bool bHasLinks = false;

	void Build(UWorld& World, const UMaxNavigationSourceData* Source, int32 Agent, const FMaxAreaMask& Areas,
	           const UObject* Owner = nullptr, FMaxNavRoutePlanner::FBlocked Veto = {},
	           TConstArrayView<TWeakObjectPtr<ULevel>> Fragments = {});
	int32 Closest(FVector P, FVector Extent, FName Exact = NAME_None) const;
	FMaxNavResult Route(const FMaxNavRequest& Q, UWorld* CollisionWorld) const;
	FMaxNavPolicy Resolve(FVector P) const;
	static FIntVector Cell(FVector P);
};
