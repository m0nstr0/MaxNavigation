#pragma once

#include "Subsystems/WorldSubsystem.h"
#include "MaxNavObstacles.generated.h"

class UShapeComponent;
class UNavModifierComponent;

/** Per-world graph view of UE Dynamic Obstacles. Navigation data is optional. */
UCLASS()

class MAXNAVIGATION_API UMaxNavObstacleSubsystem : public UTickableWorldSubsystem
{
	GENERATED_BODY()

public:
	/** Place a world-fixed, owner-scoped exclusion sphere in cm. */
	UFUNCTION(BlueprintCallable, Category = "Navigation")
	void Block(AActor* Owner, FVector Center, float Radius);

	/** Remove only the scripted shapes belonging to this actor. */
	UFUNCTION(BlueprintCallable, Category = "Navigation")
	void Release(AActor* Owner);

	/** True for hard areas. Soft areas add traversal cost through Penalty. */
	bool Test(FVector A, FVector B, bool bLeaving, double* Penalty = nullptr) const;

	/** Add an existing UE shape to the graph immediately. */
	void RegisterShape(UShapeComponent* Shape);

	/** Enumerate current debug bounds without exposing component references. Game thread only. */
	void ForEachArea(TFunctionRef<void(const FBox&, bool)> Visitor) const;

	/** Changes include moves, removal and changes of area class. */
	uint32 Revision() const
	{
		return Serial;
	}

	virtual TStatId GetStatId() const override;
	virtual void Tick(float DeltaTime) override;
	virtual void OnWorldBeginPlay(UWorld& World) override;
	virtual void Deinitialize() override;

private:
	struct FEntry
	{
		TWeakObjectPtr<UShapeComponent> Shape;
		FBox Bounds{ForceInit};
		bool bHard = true;
	};

	struct FModifier
	{
		TWeakObjectPtr<UNavModifierComponent> Source;
		FBox Bounds{ForceInit};
		TWeakObjectPtr<UClass> Area;
	};

	TArray<FModifier> Modifiers;
	TArray<FEntry> Entries;
	TArray<TWeakObjectPtr<UShapeComponent>> Created;
	uint32 Serial = 0;
	double NextPoll = 0.;
	FDelegateHandle SpawnHandle;
	void Observe(AActor* Actor);
};
