#pragma once

#include "Components/ActorComponent.h"
#include "MaxDynamicObstacleComponent.generated.h"

class UBoxComponent;

UENUM(BlueprintType)
enum class EMaxObstaclePolicy : uint8
{
	Auto,
	Force,
	Exclude
};

/** A settled blocking prop contributes a local navigation modifier, never additional physics collision. */
UCLASS(ClassGroup = Navigation, meta = (BlueprintSpawnableComponent))

class MAXNAVIGATION_API UMaxDynamicObstacleComponent : public UActorComponent
{
	GENERATED_BODY()

public:
	UMaxDynamicObstacleComponent();

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Navigation")
	EMaxObstaclePolicy Policy = EMaxObstaclePolicy::Auto;

	UPROPERTY(EditAnywhere, Category = "Navigation", meta = (ClampMin = "1", Units = "cm"))
	float MinimumWidth = 60.f;

	UPROPERTY(EditAnywhere, Category = "Navigation", meta = (ClampMin = "1", Units = "cm"))
	float MinimumHeight = 46.f;

	/** Optional game gate, e.g. an opened door or an active scripted blocker. */
	virtual bool AllowsAutomaticUpdate() const
	{
		return true;
	}

	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type Reason) override;
	virtual void TickComponent(float Delta, ELevelTick Type, FActorComponentTickFunction* Function) override;

private:
	UPROPERTY(Transient)
	TObjectPtr<UBoxComponent> Shape;

	FBox LastBounds{ForceInit};
	void DropShape();
};
