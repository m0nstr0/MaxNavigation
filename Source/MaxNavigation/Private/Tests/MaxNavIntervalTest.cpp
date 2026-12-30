#if WITH_DEV_AUTOMATION_TESTS
#include "MaxNavGraph.h"
#include "Async/Async.h"
#include "Misc/AutomationTest.h"
#include "NavMesh/RecastQueryFilter.h"

namespace MaxIntervalTests
{
/** Each directed pair crosses several empty cells. Two other links share the first segment. */
static void BuildGraph(FMaxNavGraph& Graph)
{
	Graph.bHasLinks = true;
	for (int32 I = 0; I < 140; ++I)
	{
		const double Y = I * 500.;
		Graph.Positions.Emplace(-800., Y, 0.);
		Graph.Positions.Emplace(800., Y, 0.);
		Graph.Outgoing.AddDefaulted_GetRef().Add({2 * I + 1});
		Graph.Outgoing.AddDefaulted_GetRef().Add({2 * I});
	}
	Graph.Outgoing[0].Add({1, INDEX_NONE, 2, 1});
	Graph.Outgoing[0].Add({1, INDEX_NONE, 3, 1});
	Graph.IndexConnections();
}

/** A wall with an explicit height range, or a weighted area with optional replacement. */
static FMaxNavAreaData Area(double Low, double High, int32 Row, int32 Id, int32 Replace = INDEX_NONE)
{
	const FAreaNavModifier Box(FVector((High - Low) * .5, 20., 10.), FTransform(FVector((Low + High) * .5, Row * 500., 50.)), nullptr);
	return {Box, Box.GetBounds(), TEXT("TestArea"), Id, Replace, 1, Id == INDEX_NONE};
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FCenterline, "Max.Navigation.Intervals.Centerline", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FCenterline::RunTest(const FString&)
{
	const FAreaNavModifier Cylinder(100.f, 200.f, FTransform(FVector(0., 0., -100.)), nullptr);
	FMaxNavAreaData Area{Cylinder, Cylinder.GetBounds(), TEXT("Sphere"), INDEX_NONE, INDEX_NONE, 0, true};
	double First, Last;
	auto Crosses = [&](double Y, double Z)
	{
		return Area.Clip(FVector(-200., Y, Z), FVector(200., Y, Z), 34., First, Last);
	};
	TestTrue(TEXT("Physical clearance includes the agent"), Crosses(125., 0.));
	Area.bCenterlineSphere = true;
	TestFalse(TEXT("Authored clearance excludes the agent"), Crosses(125., 0.));
	TestFalse(TEXT("No corner outside the sphere"), Crosses(80., 80.));
	TestFalse(TEXT("Tangent remains open"), Crosses(100., 0.));
	TestTrue(TEXT("Crossing is blocked"), Crosses(0., 0.) && First == .25 && Last == .75);
	TestTrue(TEXT("Vertical crossing"), Area.Clip(FVector(0., 0., -200.), FVector(0., 0., 200.), 34., First, Last)
		&& First == .25 && Last == .75);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRegional, "Max.Navigation.Intervals.Regional", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRegional::RunTest(const FString&)
{
	FMaxNavGraph Graph;
	BuildGraph(Graph);
	TestEqual(TEXT("One segment per pair"), Graph.Segments.Num(), 140);
	TestEqual(TEXT("Shared reverse"), Graph.Outgoing[1][0].Segment, Graph.Incoming[1][0].Segment);
	TestEqual(TEXT("Shared parallel"), Graph.Outgoing[0][2].Segment, Graph.Outgoing[0][0].Segment);

	auto Before = MakeShared<FMaxNavTraversalData>();
	Before->Lift = 50.;
	Before->Radius = 34.;
	Before->Areas = {Area(-10., 10., 0, INDEX_NONE), Area(-10., 10., 70, 2), Area(-50., 50., 0, 3)};
	Before->Compile(Graph);
	TSet<int32> Found;
	Graph.CollectSegments(Before->FootBounds(Before->Areas[0].Shape.GetBounds()), Found);
	TestTrue(TEXT("Interior cell finds both outside endpoints"), Found.Num() == 1 && Found.Contains(0));
	const auto* Wall = Before->Find(0, RECAST_DEFAULT_AREA);
	TestTrue(TEXT("Expanded wall"), Wall && Wall->Num() == 1 && FMath::IsNearlyEqual((*Wall)[0].Start, 756. / 1600.) && (*Wall)[0].Id == INDEX_NONE);

	// The worker holds the previous version while the producer moves a gate to another page.
	TFuture<bool> Worker = Async(EAsyncExecution::ThreadPool, [Pinned = TSharedPtr<const FMaxNavTraversalData>(Before)]()
	{
		double Cost = 0.;
		const FMaxGraphQueryFilter Filter(*Pinned);
		return Filter.BlockedEdge(0, false, 1600., Cost, nullptr, RECAST_DEFAULT_AREA, 1, false) &&
			!Filter.BlockedEdge(136, true, 1600., Cost, nullptr, RECAST_DEFAULT_AREA, 1, false);
	});

	FMaxNavTraversalData Next;
	Next.Lift = Before->Lift;
	Next.Radius = Before->Radius;
	Next.Areas = Before->Areas;
	Next.Areas[0] = Area(-10., 10., 136, INDEX_NONE);
	const TArray<FBox> Dirty{Before->Areas[0].Shape.GetBounds(), Next.Areas[0].Shape.GetBounds()};
	Next.Compile(Graph, &Before.Get(), Dirty);
	TestTrue(TEXT("Previous version remains usable"), Worker.Get());
	TestTrue(TEXT("No copy between disjoint dirty boxes"), Next.Pages[1] && Next.Pages[1] == Before->Pages[1]);
	TestTrue(TEXT("Copy when contents change"), Next.Pages[0] != Before->Pages[0] && Next.Pages[2] != Before->Pages[2]);
	const auto* Revealed = Next.Find(0, RECAST_DEFAULT_AREA);
	TestTrue(TEXT("Uncovered overlapping cost restored"), Revealed && Revealed->Num() == 1 && (*Revealed)[0].Id == 3);
	FMaxNavTraversalData Full;
	Full.Radius = Next.Radius;
	Full.Lift = Next.Lift;
	Full.Areas = Next.Areas;
	Full.Compile(Graph);
	for (int32 Id = 0; Id < Graph.Segments.Num(); ++Id)
	{
		const auto* Fresh = Full.Find(Id, RECAST_DEFAULT_AREA);
		const auto* Regional = Next.Find(Id, RECAST_DEFAULT_AREA);
		TestTrue(TEXT("Full and regional agree"), Fresh ? Regional && *Fresh == *Regional : !Regional);
	}
	return !HasAnyErrors();
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FCosts, "Max.Navigation.Intervals.Costs", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FCosts::RunTest(const FString&)
{
	FMaxNavGraph Graph;
	BuildGraph(Graph);
	FMaxNavTraversalData Data;
	Data.Lift = 50.;
	Data.Areas = {Area(-900., -400., 0, 2), Area(-200., 200., 0, 4, 3)};
	Data.Compile(Graph);
	auto Policy = MakeShared<FNavigationQueryFilter>();
	const FRecastQueryFilter Native;
	Policy->SetFilterImplementation(&Native);
	Policy->SetIncludeFlags(1);
	Policy->SetAreaCost(RECAST_DEFAULT_AREA, 1.f);
	Policy->SetAreaCost(2, 2.f);
	Policy->SetAreaCost(3, 3.f);
	Policy->SetAreaCost(4, 4.f);
	Policy->SetFixedAreaEnteringCost(2, 9.f);
	const FMaxGraphQueryFilter Filter(Data, Policy);
	double Cost = 0.;
	TestFalse(TEXT("Forward pass"), Filter.BlockedEdge(0, false, 1600., Cost, nullptr, RECAST_DEFAULT_AREA, 1, false));
	TestEqual(TEXT("Start inside weighted area"), Cost, 2000.);
	TestFalse(TEXT("Reverse pass"), Filter.BlockedEdge(0, true, 1600., Cost, nullptr, RECAST_DEFAULT_AREA, 1, false));
	TestEqual(TEXT("Reverse charges entry"), Cost, 2009.);
	TestFalse(TEXT("Parallel link"), Filter.BlockedEdge(0, false, 1600., Cost, nullptr, 3, 1, true));
	TestEqual(TEXT("Conditional replacement on link 3"), Cost, 4809.);
	TestTrue(TEXT("Excluded link flags"), Filter.BlockedEdge(0, false, 1600., Cost, nullptr, 3, 2, true));
	auto Deny = Policy->GetCopy();
	Deny->SetExcludedArea(4);
	const FMaxGraphQueryFilter Restricted(Data, Deny);
	TestTrue(TEXT("Exclusion after replacement"), Restricted.BlockedEdge(0, false, 1600., Cost, nullptr, 3, 1, true));
	TestFalse(TEXT("Same segment with a different base area"), Restricted.BlockedEdge(0, false, 1600., Cost, nullptr, 2, 1, true));
	TestTrue(TEXT("Arbitrary connector uses identical rules"), Restricted.Blocked(Graph.Positions[0], Graph.Positions[1], false, &Cost, nullptr, 3, 1, true));
	return !HasAnyErrors();
}
}
#endif
