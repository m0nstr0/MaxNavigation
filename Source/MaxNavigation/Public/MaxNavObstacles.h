#pragma once

#include "CoreMinimal.h"
#include "UObject/WeakObjectPtr.h"

class AActor;
class UWorld;

class UShapeComponent;
class AMaxNavigationData;

/** Value-only copy for pathfinding threads. No scene access when evaluating a segment. */
struct MAXNAVIGATION_API FMaxAreaMask
{
	struct FRegion
	{
		FBox Bounds;
		double RadiusSquared = 0.;
		float Cost = 0.f;
		float Entry = 0.f;
		bool bHard = false;
		bool operator==(const FRegion&) const = default;
	};

	TArray<FRegion> Regions;
	double Lift = 50.;
	double Radius = 31.;

	/** Outward escape applies only to the initial segment of a trapped agent. */
	bool Test(FVector A, FVector B, bool bLeaving, double* Penalty = nullptr) const;
};

/** Agent-local projection of UE navigation modifiers. Updated by the navigation dirty-area queue. */
class MAXNAVIGATION_API FMaxNavAreas
{
public:
	static FMaxNavAreas* Get(UWorld* World, int32 AgentIndex = INDEX_NONE);
	void Refresh(AMaxNavigationData& Owner);
	void RegisterShape(UShapeComponent* Shape);
	void Block(AActor* Owner, FVector Center, float Radius);
	void Release(AActor* Owner);
	void ForEachArea(TFunctionRef<void(const FBox&, bool)> Visitor) const;
	bool Test(FVector A, FVector B, bool bLeaving, double* Penalty = nullptr) const;

	uint32 Revision() const
	{
		return Serial;
	}

	const FMaxAreaMask& Snapshot() const
	{
		return Mask;
	}

private:
	FMaxAreaMask Mask;
	TWeakObjectPtr<AMaxNavigationData> Data;
	TArray<TWeakObjectPtr<UShapeComponent>> Created;
	TArray<TWeakObjectPtr<UShapeComponent>> Immediate;
	uint32 Serial = 0;
};
