#pragma once

#include "Kismet/BlueprintFunctionLibrary.h"
#include "MaxNavEditorTools.generated.h"

class UMaxNavPointBase;
class UMaxNavigationSourceData;

/** Shared undoable operations for the Max Navigation mode and editor automation. */
UCLASS()

class UMaxNavEditorTools final : public UBlueprintFunctionLibrary
{
	GENERATED_BODY()

public:
	/** Read-only preflight. Does not change any world or project settings. */
	static FText Review();

	/** Save authored properties, identities and links without modifying the map. */
	UFUNCTION(BlueprintCallable, Category = "Max|Navigation")
	static FString ExportGraph();

	/** Type for subsequent placement. */
	static UClass* GetPointClass();

	static void ChooseClass(const UClass* Type);

	/** Keep the selected point and its links, and create a named actor at its transform. */
	UFUNCTION(BlueprintCallable, Category = "Max|Navigation")
	static bool CreateNamedTarget();

	/** Migrate the selected point in one transaction, keeping incoming edges. */
	static void ChangeClass();

	/** Register the level editor mode. */
	static void Startup();

	/** Remove mode registration and release references to the old editor world. */
	static void Shutdown();

	/** Offer the same mode through the Tools menu. */
	static void RegisterMenus();

	/** Return the persistent level currently editable outside PIE. */
	static UMaxNavigationSourceData* Level();

	/** Start editing the current level graph. */
	UFUNCTION(BlueprintCallable, Category = "Max|Navigation")
	static void OpenMode();

	/** Return to the default editor without persisting any changes automatically. */
	UFUNCTION(BlueprintCallable, Category = "Max|Navigation")
	static void CloseMode();

	/** Return the editable graph in its stable level order. */
	UFUNCTION(BlueprintPure, Category = "Max|Navigation")
	static TArray<UMaxNavPointBase*> GetPoints();

	/** Create a floor marker and calculate its incoming and outgoing links. */
	UFUNCTION(BlueprintCallable, Category = "Max|Navigation")
	static UMaxNavPointBase* AddPoint(FVector Location);

	/** Move one marker in world space and honour the project rebuild preference. */
	UFUNCTION(BlueprintCallable, Category = "Max|Navigation")
	static bool MovePoint(UMaxNavPointBase* Point, FVector Location);

	/** Edit one pair until its next explicit or automatic recalculation. */
	UFUNCTION(BlueprintCallable, Category = "Max|Navigation")
	static bool ConnectPoints(UMaxNavPointBase* From, UMaxNavPointBase* To, bool bBothWays, bool bRemove = false);

	/** Rebuild the current selection or the whole graph as one undoable operation. */
	UFUNCTION(BlueprintCallable, Category = "Max|Navigation")
	static int32 CalculateLinks(bool bAllPoints = false, bool bPreview = true);

	/** Remove navigation points and their incident edges. Named targets belong to the FSM. */
	UFUNCTION(BlueprintCallable, Category = "Max|Navigation")
	static int32 DeletePoints();

	/** Update the active selection and details. */
	UFUNCTION(BlueprintCallable, Category = "Max|Navigation")
	static void SelectPoints(const TArray<UMaxNavPointBase*>& Points);

	/** Read the active selection in pick order. */
	static TArray<UMaxNavPointBase*> Selection();

	/** Transient navigation comparison fixture for gameplay tests. */
	UFUNCTION(BlueprintCallable, Category = "Max|Navigation")
	static bool AddComparisonBounds();
};
