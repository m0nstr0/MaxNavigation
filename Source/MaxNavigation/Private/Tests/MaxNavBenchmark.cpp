#if WITH_DEV_AUTOMATION_TESTS
#include "MaxNavGraph.h"
#include "MaxNavigationData.h"
#include "NavigationSystem.h"
#include "AI/Navigation/NavigationDirtyArea.h"
#include "Components/BoxComponent.h"
#include "GameFramework/WorldSettings.h"
#include "NavAreas/NavArea_Null.h"
#include "NavAreas/NavArea_Obstacle.h"
#include "HAL/IConsoleManager.h"
#include "Misc/Crc.h"
#include "Misc/CommandLine.h"
#include "ProfilingDebugging/CpuProfilerTrace.h"

/** Opt-in, synchronous PIE replay. Keep both measured implementations on the same graph and input sequence. */
struct FMaxNavBenchmark
{
	/** Supply two anchors bracketing an unlocked passage. The probe has no physical collision. */
	static void Run(const TArray<FString>& Args, UWorld* World)
	{
		if (!World || World->WorldType != EWorldType::PIE || Args.Num() != 2)
		{
			return;
		}
		auto* Data = AMaxNavigationData::ForAgent(World);
		auto* System = FNavigationSystem::GetCurrent<UNavigationSystemV1>(World);
		const auto Graph = Data ? Data->Read() : nullptr;
		const int32 A = FCString::Atoi(*Args[0]);
		const int32 B = FCString::Atoi(*Args[1]);
		if (!System || !Graph || !Graph->Positions.IsValidIndex(A) || !Graph->Positions.IsValidIndex(B) || A == B)
		{
			return;
		}

		const FVector Start = Graph->Positions[A];
		const FVector Goal = Graph->Positions[B];
		const FBox Gate = FBox::BuildAABB((Start + Goal) * .5 + FVector(0, 0, 130), FVector(12.5, 75, 130));
		TArray<FNavigationDirtyArea> Dirty;
		Dirty.Emplace(Gate, ENavigationDirtyFlag::DynamicModifier);
		auto MakeProbe = [&](UClass* Area)
		{
			auto* Probe = NewObject<UBoxComponent>(World->GetWorldSettings(), NAME_None, RF_Transient);
			Probe->SetCollisionEnabled(ECollisionEnabled::NoCollision);
			Probe->SetGenerateOverlapEvents(false);
			Probe->SetWorldLocation(Gate.GetCenter());
			Probe->InitBoxExtent(Gate.GetExtent());
			Probe->bDynamicObstacle = true;
			Probe->SetAreaClassOverride(Area);
			Probe->SetCanEverAffectNavigation(true);
			Probe->RegisterComponent();
			return Probe;
		};
		auto Replay = [&](bool bWeighted)
		{
			TSharedPtr<const FMaxNavTraversalData> Areas;
			Data->Read(&Areas);
			FRandomStream Random(12345);
			int32 Complete = 0;
			int32 Visited = 0;
			double Total = 0.;
			uint32 Signature = 0;
			for (int32 I = -32; I < 512; ++I)
			{
				const int32 From = I % 8 ? Random.RandHelper(Graph->Positions.Num()) : A;
				const int32 To = I % 8 ? Random.RandHelper(Graph->Positions.Num()) : B;
				FPathFindingQueryData Request(nullptr, Graph->Positions[From], Graph->Positions[To], nullptr, 0, false);
				FMaxNavConstraints Constraints;
				Constraints.Exact = Graph->Names[To];
				Request.bAllowPartialPaths = true;
				FMaxNavLeg Result;
				if (I < 0)
				{
					Graph->Route(Request, Constraints, nullptr, *Areas);
					continue;
				}
				if (bWeighted)
				{
					TRACE_CPUPROFILER_EVENT_SCOPE(MaxNavBench_Weighted);
					Result = Graph->Route(Request, Constraints, nullptr, *Areas);
				}
				else
				{
					TRACE_CPUPROFILER_EVENT_SCOPE(MaxNavBench_Regular);
					Result = Graph->Route(Request, Constraints, nullptr, *Areas);
				}
				Complete += Result.bComplete;
				Visited += Result.Info.Visited;
				Total += Result.Cost;
				// Outside timing scopes, compare every visited path and cost to 0.01 cost units.
				const int64 Rounded = FMath::RoundToInt64(Result.Cost * 100.);
				Signature = FCrc::MemCrc32(&Rounded, sizeof(Rounded), Signature);
				Signature = FCrc::MemCrc32(&Result.bComplete, sizeof(Result.bComplete), Signature);
				for (const auto& Point : Result.Points)
				{
					Signature = FCrc::MemCrc32(&Point.NodeRef, sizeof(Point.NodeRef), Signature);
				}
			}
			// Compare the page lookup with a fresh geometric clip on every directed edge.
			// Do this outside the measured scopes, including off-mesh area flags and reverse edges.
			int32 Checked = 0;
			int32 Mismatches = 0;
			const FMaxGraphQueryFilter Probe(*Areas);
			for (int32 From = 0; From < Graph->Outgoing.Num(); ++From)
			{
				for (const auto& Edge : Graph->Outgoing[From])
				{
					const auto& S = Graph->Segments[Edge.Segment];
					const bool bLink = Edge.AreaId != INDEX_NONE;
					const int32 Id = bLink ? Edge.AreaId : RECAST_DEFAULT_AREA;
					double Prepared = 0.;
					double Direct = 0.;
					const bool bBlocked = Probe.BlockedEdge(Edge.Segment, From == S.B, S.Length, Prepared, nullptr, Id, Edge.Flags, bLink);
					const bool bReference = Probe.Blocked(Graph->Positions[From], Graph->Positions[Edge.To], false, &Direct, nullptr, Id, Edge.Flags, bLink);
					++Checked;
					if (bBlocked != bReference || (!bBlocked && !FMath::IsNearlyEqual(Prepared, Direct, .001)))
					{
						++Mismatches;
					}
				}
			}
			UE_LOG(LogTemp, Display, TEXT("NavBench directed=%d segments=%d mismatches=%d radius=%.1f"), Checked, Graph->Segments.Num(), Mismatches, Areas->Radius);
			UE_LOG(LogTemp, Display, TEXT("NavBench weighted=%d nodes=%d complete=%d visited=%d cost=%.4f routes=%08x areas=%d"), bWeighted, Graph->Positions.Num(), Complete, Visited, Total, Signature, Areas->Areas.Num());
		};

		System->ProcessPendingOctreeUpdates();
		Data->RefreshGraph();
		Replay(false);
		// Measure the public UE APIs in pairs. Alternate first caller to balance hot caches.
		// Keep the workload opt-in so existing route-only traces remain comparable.
		if (FParse::Param(FCommandLine::Get(), TEXT("MaxNavCompareProbes")))
		{
			FRandomStream Stream(12345);
			int32 Mismatches = 0;
			int32 Complete = 0;
			for (int32 I = 0; I < 512; ++I)
			{
				const int32 From = Stream.RandHelper(Graph->Positions.Num());
				const int32 To = Stream.RandHelper(Graph->Positions.Num());
				FPathFindingQuery Query(World->GetWorldSettings(), *Data, Graph->Positions[From], Graph->Positions[To]);
				Query.SetAllowPartialPaths(false);
				auto Full = [&]()
				{
					TRACE_CPUPROFILER_EVENT_SCOPE(MaxNavBench_FullQuery);
					const auto Route = System->FindPathSync(Data->GetConfig(), Query);
					return Route.IsSuccessful() && Route.Path && !Route.IsPartial();
				};
				auto Exists = [&]()
				{
					TRACE_CPUPROFILER_EVENT_SCOPE(MaxNavBench_TestQuery);
					return System->TestPathSync(Query);
				};
				const bool First = I % 2 ? Full() : Exists();
				const bool Second = I % 2 ? Exists() : Full();
				Mismatches += First != Second;
				Complete += First;
			}
			UE_LOG(LogTemp, Display, TEXT("NavBench probes=512 complete=%d mismatches=%d"), Complete, Mismatches);
		}
		int32 Matched = 0;
		for (int32 I = 0; I < 64; ++I)
		{
			auto* Probe = MakeProbe(UNavArea_Null::StaticClass());
			System->ProcessPendingOctreeUpdates();
			{
				TRACE_CPUPROFILER_EVENT_SCOPE(MaxNavBench_Close);
				Data->RebuildDirtyAreas(Dirty);
			}
			Matched += Data->IsBlocked(Start, Goal, false);
			Probe->DestroyComponent();
			System->ProcessPendingOctreeUpdates();
			{
				TRACE_CPUPROFILER_EVENT_SCOPE(MaxNavBench_Open);
				Data->RebuildDirtyAreas(Dirty);
			}
			Matched += !Data->IsBlocked(Start, Goal, false);
		}
		auto* Weighted = MakeProbe(UNavArea_Obstacle::StaticClass());
		System->ProcessPendingOctreeUpdates();
		Data->RebuildDirtyAreas(Dirty);
		Replay(true);
		Weighted->DestroyComponent();
		System->ProcessPendingOctreeUpdates();
		Data->RebuildDirtyAreas(Dirty);
		// Relocate one source between disjoint octree boxes. Compare both ends of the
		// original segment, including changes where neither anchor falls in the dirty box.
		auto* Moving = MakeProbe(UNavArea_Null::StaticClass());
		System->ProcessPendingOctreeUpdates();
		Data->RebuildDirtyAreas(Dirty);
		auto CheckGate = [&](bool bExpected)
		{
			TSharedPtr<const FMaxNavTraversalData> Snapshot;
			const auto Current = Data->Read(&Snapshot);
			const FMaxGraphQueryFilter Filter(*Snapshot);
			int32 Passes = 0;
			for (int32 From : {A, B})
			{
				const int32 To = From == A ? B : A;
				for (const auto& Edge : Current->Outgoing[From])
				{
					if (Edge.To != To || Edge.AreaId != INDEX_NONE)
					{
						continue;
					}
					const auto& Segment = Current->Segments[Edge.Segment];
					double Cost = 0.;
					const bool bPrepared = Filter.BlockedEdge(Edge.Segment, From == Segment.B, Segment.Length, Cost, nullptr, RECAST_DEFAULT_AREA, Edge.Flags, false);
					Passes += bExpected == bPrepared && bPrepared == Filter.Blocked(Current->Positions[From], Current->Positions[To]);
					break;
				}
			}
			return Passes;
		};
		int32 Moved = CheckGate(true);
		const FVector Offset(0., 750., 0.);
		Dirty.Emplace(Gate.ShiftBy(Offset), ENavigationDirtyFlag::DynamicModifier);
		for (const bool bClose : {false, true})
		{
			Moving->SetWorldLocation(Gate.GetCenter() + (bClose ? FVector::ZeroVector : Offset));
			System->ProcessPendingOctreeUpdates();
			Data->RebuildDirtyAreas(Dirty);
			Moved += CheckGate(bClose);
		}
		Moving->DestroyComponent();
		System->ProcessPendingOctreeUpdates();
		Data->RebuildDirtyAreas(Dirty);
		Moved += CheckGate(false);
		UE_LOG(LogTemp, Display, TEXT("NavBench transitions=%d/128 moved=%d/8"), Matched, Moved);
	}
};

static FAutoConsoleCommandWithWorldAndArgs MaxNavRunBenchmark(TEXT("MaxNavigation.Benchmark"), TEXT("PIE only: time routes and a temporary X-facing gate between two waypoint indices."), FConsoleCommandWithWorldAndArgsDelegate::CreateStatic(&FMaxNavBenchmark::Run));
#endif
