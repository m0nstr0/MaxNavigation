#pragma once

#include "Navigation/CrowdFollowingComponent.h"
#include "MaxNavFollowingComponent.generated.h"

UENUM(BlueprintType)
enum class EMaxAvoidanceMode : uint8
{
	RVO,
	DetourCrowd,
	Custom,
	None
};

/** Inputs to an optional steering strategy. Velocities are world cm/s. */
USTRUCT(BlueprintType)

struct MAXNAVIGATION_API FMaxAvoidanceContext
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "Avoidance")
	FVector Feet = FVector::ZeroVector;

	UPROPERTY(BlueprintReadOnly, Category = "Avoidance")
	FVector Velocity = FVector::ZeroVector;

	UPROPERTY(BlueprintReadOnly, Category = "Avoidance")
	FVector Desired = FVector::ZeroVector;

	UPROPERTY(BlueprintReadOnly, Category = "Avoidance")
	TArray<TObjectPtr<APawn>> Neighbours;

	UPROPERTY(BlueprintReadOnly, Category = "Avoidance")
	float Radius = 0.f;
};

/** Implement in C++ or Blueprint. Return zero to yield for this frame. */
UCLASS(EditInlineNew, Blueprintable, DefaultToInstanced)

class MAXNAVIGATION_API UMaxNavAvoidanceStrategy : public UObject
{
	GENERATED_BODY()

public:
	UFUNCTION(BlueprintNativeEvent, Category = "Avoidance")
	FVector Steer(APawn* Agent, const FMaxAvoidanceContext& Input) const;
};

/** Uses only one steering authority per move. A mesh corridor is required for Detour Crowd. */
UCLASS(ClassGroup = AI)

class MAXNAVIGATION_API UMaxNavFollowingComponent : public UCrowdFollowingComponent
{
	GENERATED_BODY()

public:
	UMaxNavFollowingComponent(const FObjectInitializer& Initializer = FObjectInitializer::Get());

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Avoidance")
	EMaxAvoidanceMode AvoidanceMode = EMaxAvoidanceMode::RVO;

	UPROPERTY(EditAnywhere, Instanced, BlueprintReadWrite, Category = "Avoidance")
	TObjectPtr<UMaxNavAvoidanceStrategy> Strategy;

	virtual FAIRequestID RequestMove(const FAIMoveRequest& RequestData, FNavPathSharedPtr InPath) override;

protected:
	/** Cancel a pending smart traversal if its provider disappears or revokes access. */
	virtual void TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* TickFunction) override;
	virtual void FollowPathSegment(float DeltaTime) override;
	virtual void OnPathFinished(const FPathFollowingResult& Result) override;

private:
	TWeakObjectPtr<class UCharacterMovementComponent> ManagedMovement;
	bool bOriginalRVO = false;
	bool bExternal = false;

	void RestoreSteering();
};
