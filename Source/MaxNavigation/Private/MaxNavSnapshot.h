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

	void Build(UWorld& World, const UMaxNavigationSourceData* Source, int32 Agent, const FMaxAreaMask& Areas,
	           TConstArrayView<TWeakObjectPtr<ULevel>> Fragments = {}, AMaxNavigationData* Provider = nullptr);
	void DeniedLinks(const UObject* Owner, TSet<int32>& Out) const;
	TBitArray<> Reachable(const FMaxNavRequest& Q, UWorld* World) const;
	int32 Closest(FVector P, FVector Extent, FName Exact = NAME_None) const;
	FMaxNavResult Route(const FMaxNavRequest& Q, UWorld* CollisionWorld, const FMaxNavRoutePlanner::FBlocked* Veto = nullptr) const;
	FMaxNavPolicy Resolve(FVector P) const;
	static FIntVector Cell(FVector P);
};
