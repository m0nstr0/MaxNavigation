#include "MaxNavGraph.h"
#include "Misc/AutomationTest.h"

#if WITH_DEV_AUTOMATION_TESTS
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FMaxNavPolicyTest, "Max.Navigation.Hybrid", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FMaxNavPolicyTest::RunTest(const FString& Params)
{
	FPathFindingQueryData Query(nullptr, FVector::ZeroVector, FVector(100, 0, 0), nullptr, 0, false);
	for (const auto Order : {EMaxRoutePriority::WaypointsFirst, EMaxRoutePriority::RecastFirst})
	{
		const FMaxNavPolicy Policy{EMaxRouteMode::Hybrid, Order};
		for (int First = 0; First < 4; ++First)
		{
			for (int Second = 0; Second < 4; ++Second)
			{
				int Count = 0;
				auto Attempt = [&](bool Mesh)
				{
					const bool Primary = Mesh == (Order == EMaxRoutePriority::RecastFirst);
					TestTrue(TEXT("Order"), Primary == (Count++ == 0));
					const int Kind = Primary ? First : Second;
					FMaxNavLeg R;
					R.bUsedRecast = Mesh;
					R.bComplete = Kind >= 2;
					if (Kind > 0)
					{
						R.Points.Emplace(Kind == 3 ? Query.EndLocation : FVector(15, 0, 0));
					}
					return R;
				};
				auto Result = FMaxNavGraph::Select(Policy, Query, {}, [&](const auto&, const auto&)
				                                          { return Attempt(false); }, [&](const auto&, const auto&)
				                                          { return Attempt(true); });
				TestEqual(TEXT("Retry all incomplete routes"), Count, First == 3 ? 1 : 2);
				TestEqual(TEXT("Retry retained on failure"), Result.bFallback, First != 3);
				TestTrue(TEXT("Keep original goal"), Query.EndLocation.Equals(FVector(100, 0, 0)));
				TestEqual(TEXT("Only a complete route counts"), Result.bComplete, First == 3 || Second == 3);
				TestTrue(TEXT("No rejected prefix when partial disabled"), Result.bComplete || Result.Points.IsEmpty());
			}
		}
	}
	// A complete surface path outside the budget must not mask an affordable fallback.
	Query.CostLimit = 110.;
	const FMaxNavPolicy Hybrid{EMaxRouteMode::Hybrid, EMaxRoutePriority::RecastFirst};
	auto Graph = [](const FPathFindingQueryData& Part, const FMaxNavConstraints&)
	{
		FMaxNavLeg R;
		R.Points.Emplace(Part.StartLocation);
		R.Points.Emplace(Part.EndLocation);
		R.Cost = FVector::Distance(Part.StartLocation, Part.EndLocation);
		R.bComplete = true;
		return R;
	};
	auto Expensive = [&](const auto& Part, const auto& Rules)
	{
		auto Leg = Graph(Part, Rules);
		Leg.Cost = 111.;
		return Leg;
	};
	TestTrue(TEXT("Fallback within budget"), FMaxNavGraph::Select(Hybrid, Query, {}, Graph, Expensive).bFallback);
	auto Left = [&](const auto& Part, const auto& Rules)
	{
		return FMath::Max(Part.StartLocation.X, Part.EndLocation.X) <= 50. ? Graph(Part, Rules) : FMaxNavLeg{};
	};
	auto Right = [&](const auto& Part, const auto& Rules)
	{
		auto R = FMath::Min(Part.StartLocation.X, Part.EndLocation.X) >= 50. ? Graph(Part, Rules) : FMaxNavLeg{};
		if (!R.Points.IsEmpty())
		{
			R.Points[0].CustomNavLinkId = FNavLinkId(42);
		}
		return R;
	};
	const FVector Mid(50., 0., 0.);
	TArray<FMaxNavGraph::FPortal> Portals{{Mid, NAME_None, Mid, true, false}};
	auto Route = [&]() { return FMaxNavGraph::Compose(Query, {}, Hybrid, {}, Portals, Left, Right); };
	const auto Forward = Route();
	TestTrue(TEXT("One seam retaining outgoing smart link"), Forward.bComplete && Forward.bUsedRecast && Forward.Points.Num() == 3 &&
		Forward.Points[1].CustomNavLinkId == FNavLinkId(42) && Forward.Cost == 100.);
	Swap(Query.StartLocation, Query.EndLocation);
	TestFalse(TEXT("One-way portal"), Route().bComplete);
	Portals[0].Leave = true;
	TestTrue(TEXT("Reverse enabled"), Route().bComplete);
	Query.CostLimit = 99.;
	TestFalse(TEXT("Shared budget across legs"), Route().bComplete);
	Portals.Reset();
	TestFalse(TEXT("Blocked crossing"), Route().bComplete);
	return true;
}
#endif
