#include "MaxNavQuery.h"
#include "Misc/AutomationTest.h"

#if WITH_DEV_AUTOMATION_TESTS
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FMaxNavPolicyTest, "Max.Navigation.Hybrid", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FMaxNavPolicyTest::RunTest(const FString& Params)
{
	FMaxNavRequest Query{FVector::ZeroVector, FVector(100, 0, 0)};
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
					FMaxNavResult R;
					R.bUsedRecast = Mesh;
					R.bComplete = Kind >= 2;
					if (Kind > 0)
					{
						R.Points.Emplace(Kind == 3 ? Query.Goal : FVector(15, 0, 0));
					}
					return R;
				};
				auto Result = FMaxNavRoutePlanner::Select(Policy, Query, [&](const auto&)
				                                          { return Attempt(false); }, [&](const auto&)
				                                          { return Attempt(true); });
				TestEqual(TEXT("Retry all incomplete routes"), Count, First == 3 ? 1 : 2);
				TestEqual(TEXT("Retry retained on failure"), Result.bFallback, First != 3);
				TestTrue(TEXT("Keep original goal"), Result.RequestedGoal.Equals(Query.Goal));
				TestEqual(TEXT("Only a complete route counts"), Result.bComplete, First == 3 || Second == 3);
				TestTrue(TEXT("No rejected prefix when partial disabled"), Result.bComplete || Result.Points.IsEmpty());
			}
		}
	}
	return true;
}
#endif
