#include "MaxNavFollowingComponent.h"
#include "AIController.h"
#include "NavMesh/NavMeshPath.h"
#include "GameFramework/CharacterMovementComponent.h"
#include "GameFramework/Pawn.h"
#include "Engine/World.h"
#include "MaxNavObstacles.h"
#include "EngineUtils.h"
#include "NavigationSystem.h"
#include "NavLinkCustomComponent.h"
#include "NavLinkCustomInterface.h"

FVector UMaxNavAvoidanceStrategy::Steer_Implementation(APawn* Agent, const FMaxAvoidanceContext& Input) const
{
	FVector Choice = Input.Desired;
	const FVector Direction = Choice.GetSafeNormal2D();
	for (APawn* Pawn : Input.Neighbours)
	{
		if (!IsValid(Pawn))
		{
			continue;
		}
		const FVector Delta = Pawn->GetNavAgentLocation() - Input.Feet;
		const double Ahead = FVector::DotProduct(Direction, Delta);
		if (Agent && FMath::Abs(Delta.Z) > Agent->GetSimpleCollisionHalfHeight() + Pawn->GetSimpleCollisionHalfHeight())
		{
			continue;
		}
		if (Ahead > 0. && Ahead < Input.Radius * 4. && (Delta - Direction * Ahead).Size2D() < Input.Radius * 2.)
		{
			Choice += FVector::CrossProduct(FVector::UpVector, Direction) * Input.Desired.Size2D() * .65;
		}
	}
	return Choice.GetClampedToMaxSize(Input.Desired.Size());
}

UMaxNavFollowingComponent::UMaxNavFollowingComponent(const FObjectInitializer& Initializer) : Super(Initializer)
{
	SimulationState = ECrowdSimulationState::Disabled;
}

void UMaxNavFollowingComponent::RestoreSteering()
{
	if (auto* Movement = ManagedMovement.Get())
	{
		Movement->SetAvoidanceEnabled(bOriginalRVO);
	}
	ManagedMovement.Reset();
	bExternal = false;
}

FAIRequestID UMaxNavFollowingComponent::RequestMove(const FAIMoveRequest& RequestData, FNavPathSharedPtr InPath)
{
	if (!InPath.IsValid() || !InPath->IsValid())
	{
		return Super::RequestMove(RequestData, InPath);
	}
	if (GetStatus() != EPathFollowingStatus::Idle)
	{
		AbortMove(*this, FPathFollowingResultFlags::NewRequest, FAIRequestID::CurrentRequest, EPathFollowingVelocityMode::Keep);
	}
	const auto* Corridor = InPath->CastPath<FNavMeshPath>();
	const bool Detour = AvoidanceMode == EMaxAvoidanceMode::DetourCrowd && Corridor && !Corridor->PathCorridor.IsEmpty();
	SetCrowdSimulationState(Detour ? ECrowdSimulationState::Enabled : ECrowdSimulationState::Disabled);
	auto* Controller = Cast<AAIController>(GetOwner());
	APawn* Pawn = Controller ? Controller->GetPawn() : nullptr;
	bExternal = AvoidanceMode == EMaxAvoidanceMode::Custom && Strategy;
	if (auto* Movement = Pawn ? Cast<UCharacterMovementComponent>(Pawn->GetMovementComponent()) : nullptr)
	{
		ManagedMovement = Movement;
		bOriginalRVO = Movement->bUseRVOAvoidance;
		Movement->SetAvoidanceEnabled(!IsCrowdSimulationEnabled() && !bExternal && AvoidanceMode != EMaxAvoidanceMode::None);
	}
	const auto Id = Super::RequestMove(RequestData, InPath);
	if (!Id.IsValid())
	{
		RestoreSteering();
	}
	return Id;
}

void UMaxNavFollowingComponent::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* TickFunction)
{
	// A path can outlive a streamed proxy. Never turn a missing smart jump into a straight segment.
	const auto CurrentPath = GetPath();
	// A traversal can pause path following while the game drives the link.
	// Keep validating its ID until the owner resumes or cancels this move.
	const auto State = GetStatus();
	if (CurrentPath && (State == EPathFollowingStatus::Moving || State == EPathFollowingStatus::Paused))
	{
		const auto& Points = CurrentPath->GetPathPoints();
		const int32 Start = int32(GetCurrentPathIndex());
		for (int32 I = FMath::Max(0, Start); I < Points.Num() && I <= Start + 1; ++I)
		{
			const auto Id = Points[I].CustomNavLinkId;
			if (Id == FNavLinkId::Invalid)
			{
				continue;
			}
			const auto* System = FNavigationSystem::GetCurrent<UNavigationSystemV1>(GetWorld());
			auto* Link = System ? System->GetCustomLink(Id) : nullptr;
			const auto* Smart = Link ? Cast<UNavLinkCustomComponent>(Link->GetLinkOwner()) : nullptr;
			if (!Link || (Smart && !Smart->IsEnabled()) || !Link->IsLinkPathfindingAllowed(GetOwner()))
			{
				AbortMove(*this, FPathFollowingResultFlags::InvalidPath, GetCurrentRequestId());
				return;
			}
		}
	}
	Super::TickComponent(DeltaTime, TickType, TickFunction);
}

void UMaxNavFollowingComponent::FollowPathSegment(float DeltaTime)
{
	auto* Movement = ManagedMovement.Get();
	if (!bExternal || !Movement || !Strategy)
	{
		Super::FollowPathSegment(DeltaTime);
		return;
	}
	auto* Pawn = Movement->GetPawnOwner();
	if (!Pawn)
	{
		return;
	}
	FMaxAvoidanceContext Context;
	Context.Feet = Movement->GetActorFeetLocation();
	Context.Velocity = Movement->Velocity;
	Context.Desired = (GetCurrentTargetLocation() - Context.Feet).GetSafeNormal() * Movement->GetMaxSpeed();
	Context.Radius = Pawn->GetSimpleCollisionRadius();
	for (TActorIterator<APawn> Other(GetWorld()); Other; ++Other)
	{
		if (*Other != Pawn && FVector::DistSquared(Other->GetNavAgentLocation(), Context.Feet) < FMath::Square(Context.Radius * 6.f))
		{
			Context.Neighbours.Add(*Other);
		}
	}
	FVector Choice = Strategy->Steer(Pawn, Context).GetClampedToMaxSize(Movement->GetMaxSpeed());
	const auto* Areas = GetWorld()->GetSubsystem<UMaxNavObstacleSubsystem>();
	if (Choice.ContainsNaN() || (Areas && Areas->Test(Context.Feet, Context.Feet + Choice * DeltaTime, true)))
	{
		Choice = FVector::ZeroVector;
	}
	Movement->RequestDirectMove(Choice, false);
}

void UMaxNavFollowingComponent::OnPathFinished(const FPathFollowingResult& Result)
{
	RestoreSteering();
	Super::OnPathFinished(Result);
}
