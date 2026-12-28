#pragma once

#include "Kismet/BlueprintFunctionLibrary.h"
#include "MaxNavLibrary.generated.h"

class AAIController;

/** Complete and partial paths are distinct even when the last step lies inside the acceptance radius. */
USTRUCT(BlueprintType)

struct MAXNAVIGATION_API FMaxRoutePreview
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "Route")
	TArray<FVector> Feet;

	UPROPERTY(BlueprintReadOnly, Category = "Route")
	double Cost = 0.;

	UPROPERTY(BlueprintReadOnly, Category = "Route")
	bool bComplete = false;

	UPROPERTY(BlueprintReadOnly, Category = "Route")
	bool bUsedRecast = false;

	UPROPERTY(BlueprintReadOnly, Category = "Route")
	bool bFallback = false;
};

/** Provider-independent entry points for consumers with a pawn, a controller or an editor world. */
UCLASS()

class MAXNAVIGATION_API UMaxNavLibrary : public UBlueprintFunctionLibrary
{
	GENERATED_BODY()

public:
	/** Test only hard navigation modifiers, independent of static world collision and agent visibility. */
	UFUNCTION(BlueprintPure, Category = "Navigation", meta = (WorldContext = "WorldContextObject"))
	static bool IsRouteBlocked(const UObject* WorldContextObject, FVector FromFeet, FVector ToFeet, bool bLeaving = false);

	/** Preview on the game thread. Locations and tolerance use world centimetres at the agent's feet. */
	UFUNCTION(BlueprintCallable, Category = "Navigation", meta = (WorldContext = "WorldContextObject"))
	static FMaxRoutePreview PreviewRoute(const UObject* WorldContextObject, FVector Start, FVector Goal, float Tolerance = 20.f, bool bAllowPartial = false, int32 AgentIndex = 0);

	/** Submit a complete route to UE. Returns zero on rejection. The consumer owns animation and traversal. */
	UFUNCTION(BlueprintCallable, Category = "Navigation")
	static int64 RequestRoute(AAIController* Controller, FVector Goal, float Tolerance = 20.f, int32 AgentIndex = 0);
};
