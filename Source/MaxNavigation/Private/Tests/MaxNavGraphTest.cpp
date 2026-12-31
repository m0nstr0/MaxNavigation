#if WITH_DEV_AUTOMATION_TESTS
#include "MaxNavGraph.h"
#include "Misc/AutomationTest.h"
#include "Misc/FileHelper.h"
#include "Misc/CommandLine.h"

namespace MaxGraphTests
{
static void Prepare(FMaxNavGraph& Graph)
{
	Graph.StartRadius = Graph.GoalRadius = Graph.Height = 10.;
	for (int32 I = 0; I < Graph.Positions.Num(); ++I)
	{
		const FVector P = Graph.Positions[I];
		Graph.Bounds += P;
		Graph.Cells.FindOrAdd(Graph.Cell(P)).Points.Add(I);
		Graph.Names.Emplace(*FString::FromInt(I));
		Graph.Addresses.Add(Graph.Names.Last(), I);
	}
	Graph.IndexConnections();
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FApproachTest, "Max.Navigation.PartialApproach", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FApproachTest::RunTest(const FString&)
{
	// A second door is nearer the destination but is only reachable via a distant staircase.
	FMaxNavGraph Graph;
	Graph.Positions = {{0,0,0}, {200,0,0}, {1000,0,0}, {0,3000,-400}, {800,0,-400}};
	Graph.Outgoing.SetNum(5);
	Graph.Outgoing[0].Add({1});
	Graph.Outgoing[1].Add({2});
	Graph.Outgoing[0].Add({3});
	Graph.Outgoing[3].Add({4});
	Graph.Outgoing[4].Add({2});
	Prepare(Graph);

	FMaxNavTraversalData Walls;
	const FAreaNavModifier Near(FVector(10, 50, 50), FTransform(FVector(300,0,0)), nullptr);
	const FAreaNavModifier Far(FVector(10, 50, 50), FTransform(FVector(900,0,-200)), nullptr);
	Walls.Areas.Add({Near, Near.GetBounds(), TEXT("SameFloor"), INDEX_NONE, INDEX_NONE, 0, true});
	Walls.Areas.Add({Far, Far.GetBounds(), TEXT("Downstairs"), INDEX_NONE, INDEX_NONE, 0, true});
	Walls.Compile(Graph);
	FPathFindingQueryData Q(nullptr, Graph.Positions[0], Graph.Positions[2], nullptr, 0, false);
	FMaxNavConstraints Constraints;
	Constraints.Exact = Graph.Names[2];
	Q.bAllowPartialPaths = true;
	const auto Prefix = Graph.Route(Q, Constraints, nullptr, Walls);
	TestTrue(TEXT("Approach the door on this floor"), !Prefix.bComplete && Prefix.Points.Num() == 2 &&
		Prefix.Points.Last().Location == Graph.Positions[1] && Prefix.Info.Barrier == TEXT("SameFloor"));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDirectedTest, "Max.Navigation.Directed", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FDirectedTest::RunTest(const FString&)
{
	FMaxNavGraph Graph;
	Graph.Positions = {{0,0,0}, {200,0,0}, {400,0,0}, {200,200,0}};
	Graph.Outgoing.SetNum(4);
	Graph.Outgoing[0].Add({1});
	Graph.Outgoing[0].Add({3});
	Graph.Outgoing[1].Add({2});
	Graph.Outgoing[3].Add({2});
	Prepare(Graph);
	FMaxNavTraversalData Clear;
	FPathFindingQueryData Q(nullptr, Graph.Positions[0], Graph.Positions[2], nullptr, 0, false);
	FMaxNavConstraints Constraints;
	Constraints.Exact = Graph.Names[2];
	TestTrue(TEXT("Shortest directed path"), Graph.Route(Q, Constraints, nullptr, Clear).Cost == 400.);
	TestFalse(TEXT("Asymmetric reachability"), Graph.CanReach(2, 0));
	TestEqual(TEXT("Flood reaches both arms"), Graph.Reachable(Q, Constraints, nullptr, Clear).CountSetBits(), 4);
	TArray<FSphere> Dangers{FSphere(Graph.Positions[1], 25.)};
	Constraints.Hazards = MakeArrayView(Dangers);
	const auto Safe = Graph.Route(Q, Constraints, nullptr, Clear);
	TestTrue(TEXT("Avoid a dangerous arm"), Safe.bComplete && Safe.Points.Num() == 3 && Safe.Points[1].Location.Equals(Graph.Positions[3]));
	Dangers.Emplace(Graph.Positions[3], 25.);
	Constraints.Hazards = MakeArrayView(Dangers);
	const auto Forced = Graph.Route(Q, Constraints, nullptr, Clear);
	TestTrue(TEXT("Use a hazardous path only as a last resort"), Forced.bComplete && Forced.Info.bDanger && Forced.Cost == 400.);
	Constraints.Hazards = {};
	Q.bAllowPartialPaths = true;
	FMaxNavTraversalData Walls;
	const FAreaNavModifier Door(FVector(10, 250, 120), FTransform(FVector(320,0,0)), nullptr);
	Walls.Areas.Add({Door, Door.GetBounds(), TEXT("Door"), INDEX_NONE, INDEX_NONE, 0, true});
	Walls.Compile(Graph);
	const auto Prefix = Graph.Route(Q, Constraints, nullptr, Walls);
	TestTrue(TEXT("Blocked door returns reachable approach"), !Prefix.bComplete && Prefix.Points.Num() == 2 && Prefix.Info.Barrier == TEXT("Door"));
	TestEqual(TEXT("Flood respects cached closure"), Graph.Reachable(Q, Constraints, nullptr, Walls).CountSetBits(), 3);
	TestTrue(TEXT("No bleed into unobstructed graph"), Graph.Route(Q, Constraints, nullptr, Clear).bComplete);
	return !HasAnyErrors();
}

/** Optional text dump: map name, count, then one XYZ / neighbour count / neighbour indices row per point. */
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FGraphCorpusTest, "Max.Navigation.Corpus", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FGraphCorpusTest::RunTest(const FString&)
{
	FString Input;
	if (!FParse::Value(FCommandLine::Get(), TEXT("MaxNavGraphs="), Input))
	{
		AddInfo(TEXT("Use -MaxNavGraphs=<graph dump> for the independent route comparison."));
		return true;
	}
	TArray<FString> Rows;
	if (!FFileHelper::LoadFileToStringArray(Rows, *Input) || Rows.IsEmpty())
	{
		AddError(TEXT("Cannot load graph dump"));
		return false;
	}
	int32 Tests = 0, Maps = 0, Edges = 0;
	FMaxNavTraversalData Clear;
	for (int32 Row = 0; Row < Rows.Num(); )
	{
		TArray<FString> Fields;
		Rows[Row++].ParseIntoArrayWS(Fields);
		if (Fields.Num() != 2)
		{
			return false;
		}
		const FString Name = Fields[0];
		const int32 Count = FCString::Atoi(*Fields[1]);
		if (Count < 0 || Count > Rows.Num() - Row)
		{
			return false;
		}
		FMaxNavGraph Graph;
		Graph.Outgoing.SetNum(Count);
		for (int32 I = 0; I < Count; ++I)
		{
			Rows[Row++].ParseIntoArrayWS(Fields);
			if (Fields.Num() < 4 || Fields.Num() - 4 != FCString::Atoi(*Fields[3]))
			{
				return false;
			}
			Graph.Positions.Emplace(FCString::Atod(*Fields[0]), FCString::Atod(*Fields[1]), FCString::Atod(*Fields[2]));
			for (int32 K = 4; K < Fields.Num(); ++K)
			{
				const int32 To = FCString::Atoi(*Fields[K]);
				if (!Graph.Outgoing.IsValidIndex(To))
				{
					return false;
				}
				Graph.Outgoing[I].Add({To});
				++Edges;
			}
		}
		Prepare(Graph);
		++Maps;
		for (int32 J = 0; J < FMath::Min(Count, 6); ++J)
		{
			const int32 Start = J * Count / 6;
			// Dijkstra's algorithm without any production reachability or cost shortcuts.
			TArray<double> Dist;
			Dist.Init(DBL_MAX, Count);
			Dist[Start] = 0.;
			TBitArray<> Done(false, Count);
			for (;;)
			{
				int32 Best = INDEX_NONE;
				for (int32 I = 0; I < Count; ++I)
				{
					if (!Done[I] && Dist[I] < DBL_MAX && (Best < 0 || Dist[I] < Dist[Best]))
					{
						Best = I;
					}
				}
				if (Best < 0)
				{
					break;
				}
				Done[Best] = true;
				for (const auto& Edge : Graph.Outgoing[Best])
				{
					const double Cost = FVector::Distance(Graph.Positions[Best], Graph.Positions[Edge.To]);
					Dist[Edge.To] = FMath::Min(Dist[Edge.To], Dist[Best] + Cost);
				}
			}
			for (int32 End = 0; End < Count; End += FMath::Max(1, Count / 10))
			{
				FPathFindingQueryData Q(nullptr, Graph.Positions[Start], Graph.Positions[End], nullptr, 0, false);
				FMaxNavConstraints Constraints;
				Constraints.Exact = Graph.Names[End];
				if (Graph.Closest(Q.StartLocation, FVector(10.)) != Start)
				{
					continue; // A coincident start is ambiguous without an explicit source address.
				}
				const auto Path = Graph.Route(Q, Constraints, nullptr, Clear);
				const auto Probe = Graph.Route(Q, Constraints, nullptr, Clear, true);
				if (Probe.bComplete != Path.bComplete || !Probe.Points.IsEmpty() || Path.bComplete != Done[End] || (Path.bComplete && !FMath::IsNearlyEqual(Dist[End], Path.Cost, .01)))
				{
					AddError(FString::Printf(TEXT("%s %d -> %d: expected %.3f, got %.3f"), *Name, Start, End, Dist[End], Path.Cost));
					return false;
				}
				++Tests;
			}
		}
	}
	AddInfo(FString::Printf(TEXT("Dijkstra checks: maps=%d edges=%d routes=%d"), Maps, Edges, Tests));
	return Tests > 0;
}
}
#endif
