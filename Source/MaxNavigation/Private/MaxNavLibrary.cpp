#include "MaxNavLibrary.h"
#include "MaxNavObstacles.h"
#include "MaxNavQuery.h"
#include "AIController.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "GameFramework/Pawn.h"
#include "Navigation/PathFollowingComponent.h"

FMaxRoutePreview UMaxNavLibrary::PreviewRoute(const UObject* WorldContextObject, FVector Start, FVector Goal, float Tolerance, bool bAllowPartial, int32 AgentIndex)
{
	FMaxRoutePreview Preview;
	if (UWorld* World = GEngine->GetWorldFromContextObject(WorldContextObject, EGetWorldErrorMode::ReturnNull))
	{
		const auto Result = FMaxNavRoutePlanner::Find(*World, {Start, Goal, NAME_None, Tolerance, AgentIndex, bAllowPartial, WorldContextObject});
		for (const auto& Point : Result.Points)
		{
			Preview.Feet.Add(Point.Location);
		}
		Preview.Cost = Result.Cost;
		Preview.bComplete = Result.bComplete;
		Preview.bUsedRecast = Result.bUsedRecast;
		Preview.bFallback = Result.bFallback;
	}
	return Preview;
}

int64 UMaxNavLibrary::RequestRoute(AAIController* Controller, FVector Goal, float Tolerance, int32 AgentIndex)
{
	APawn* Agent = IsValid(Controller) ? Controller->GetPawn() : nullptr;
	if (!Agent || !Controller->GetPathFollowingComponent() || Tolerance < 0.f)
	{
		return 0;
	}
	auto Result = FMaxNavRoutePlanner::Find(*Agent->GetWorld(), {Agent->GetNavAgentLocation(), Goal, NAME_None, Tolerance, AgentIndex, false, Agent});
	if (!Result.bComplete)
	{
		return 0;
	}
	if (Result.Points.Num() < 2)
	{
		return uint32(Controller->GetPathFollowingComponent()->RequestMoveWithImmediateFinish(EPathFollowingResult::Success));
	}
	FAIMoveRequest Move(Goal);
	Move.SetAcceptanceRadius(Tolerance).SetAllowPartialPath(false).SetReachTestIncludesAgentRadius(false);
	const auto Token = Controller->GetPathFollowingComponent()->RequestMove(Move, Result.TakePath());
	return Token.IsValid() ? uint32(Token) : 0;
}

bool UMaxNavLibrary::IsRouteBlocked(const UObject* WorldContextObject, FVector FromFeet, FVector ToFeet, bool bLeaving)
{
	auto* World = WorldContextObject ? WorldContextObject->GetWorld() : nullptr;
	const auto* Areas = World ? World->GetSubsystem<UMaxNavObstacleSubsystem>() : nullptr;
	return !Areas || Areas->Test(FromFeet, ToFeet, bLeaving);
}
