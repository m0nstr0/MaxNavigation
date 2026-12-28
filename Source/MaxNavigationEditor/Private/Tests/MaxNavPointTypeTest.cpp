#if WITH_DEV_AUTOMATION_TESTS

#include "MaxNavEditorTools.h"
#include "MaxNavLevel.h"
#include "EdGraphSchema_K2.h"
#include "Engine/Blueprint.h"
#include "Engine/BlueprintGeneratedClass.h"
#include "UObject/Package.h"
#include "Kismet2/BlueprintEditorUtils.h"
#include "Kismet2/KismetEditorUtilities.h"
#include "Misc/AutomationTest.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FMaxPointTypeTest, "Max.Navigation.PointBlueprint", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

/** Exercise the actual type migration and Blueprint reinstancer in a disposable world. */
bool FMaxPointTypeTest::RunTest(const FString&)
{
	if (!FParse::Param(FCommandLine::Get(), TEXT("MaxNavEditFixture")))
	{
		AddInfo(TEXT("Requires -MaxNavEditFixture on a disposable graph."));
		return true;
	}
	auto* Level = UMaxNavEditorTools::Level();
	if (!TestNotNull(TEXT("Graph owner"), Level))
	{
		return false;
	}
	auto& Nodes = Level->NavigationPoints;
	const auto Source = Nodes.IndexOfByPredicate([](const auto& P) { return P && !P->Links.IsEmpty() && P->Links[0] && P->Links[0]->bAIN; });
	if (!TestTrue(TEXT("Fixture has an edge to an anonymous node"), Source != INDEX_NONE))
	{
		return false;
	}
	UMaxNavPointBase* Original = Nodes[Source]->Links[0];
	const int32 Index = Nodes.IndexOfByKey(Original);
	if (!TestTrue(TEXT("Incoming edge is internal to the graph"), Index != INDEX_NONE))
	{
		return false;
	}
	const auto Key = Original->NodeId;
	const auto Links = Original->Links;
	const auto Name = MakeUniqueObjectName(GetTransientPackage(), UBlueprint::StaticClass(), TEXT("BP_TestMaxNavigation"));
	auto* Blueprint = FKismetEditorUtilities::CreateBlueprint(Original->GetClass(), GetTransientPackage(), Name, BPTYPE_Normal,
	                                                       UBlueprint::StaticClass(), UBlueprintGeneratedClass::StaticClass());
	if (!TestNotNull(TEXT("Create a derived point"), Blueprint))
	{
		return false;
	}
	FEdGraphPinType Field;
	Field.PinCategory = UEdGraphSchema_K2::PC_Int;
	TestTrue(TEXT("Add user field"), FBlueprintEditorUtils::AddMemberVariable(Blueprint, TEXT("Checkpoint"), Field));
	FKismetEditorUtilities::CompileBlueprint(Blueprint);
	UClass* DefaultType = UMaxNavEditorTools::GetPointClass();
	UMaxNavEditorTools::SelectPoints({Original});
	UMaxNavEditorTools::ChooseClass(Blueprint->GeneratedClass);
	UMaxNavEditorTools::ChangeClass();
	UMaxNavEditorTools::ChooseClass(DefaultType);
	const auto* Number = FindFProperty<FIntProperty>(Nodes[Index]->GetClass(), TEXT("Checkpoint"));
	if (!TestNotNull(TEXT("New field on the level point"), Number))
	{
		return false;
	}
	Number->SetPropertyValue_InContainer(Nodes[Index].Get(), 17);
	TestTrue(TEXT("Force a new layout"), FBlueprintEditorUtils::AddMemberVariable(Blueprint, TEXT("Extra"), Field));
	FKismetEditorUtilities::CompileBlueprint(Blueprint);
	auto* Instance = Nodes[Index].Get();
	TestTrue(TEXT("No stale class"), Instance && Instance->GetClass() == Blueprint->GeneratedClass);
	if (!Instance)
	{
		return false;
	}
	const auto* Preserved = FindFProperty<FIntProperty>(Instance->GetClass(), TEXT("Checkpoint"));
	TestTrue(TEXT("Custom value"), Preserved && Preserved->GetPropertyValue_InContainer(Instance) == 17);
	TestEqual(TEXT("Persistent ID"), Instance->NodeId, Key);
	TestTrue(TEXT("Incoming edge"), Nodes[Source]->Links[0] == Instance);
	TestTrue(TEXT("Outgoing order"), Instance->Links == Links);
	UMaxNavEditorTools::SelectPoints({});
	return true;
}
#endif
