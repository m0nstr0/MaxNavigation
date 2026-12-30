#include "MaxNavEditorTools.h"

#include "MaxNavMode.h"
#include "MaxNavProjectSettings.h"
#include "MaxNavLevel.h"
#include "MaxNavigationSystem.h"
#include "MaxNavigationData.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Engine/Level.h"
#include "Misc/MessageDialog.h"
#include "ActorFactories/ActorFactory.h"

#include "Builders/CubeBuilder.h"
#include "Editor.h"
#include "EditorModeManager.h"
#include "EditorModeRegistry.h"
#include "EngineUtils.h"
#include "NavMesh/NavMeshBoundsVolume.h"
#include "NavMesh/RecastNavMesh.h"
#include "NavigationSystem.h"
#include "ToolMenus.h"

#define LOCTEXT_NAMESPACE "MaxNavigationEditor"

namespace
{
TArray<TWeakObjectPtr<UMaxNavPointBase>> Picks;
TWeakObjectPtr<UClass> ChosenClass;

/** Propagate changes to the active mode only. */
void RefreshMode(bool bGraphChanged = true)
{
	if (auto* Mode = GLevelEditorModeTools().GetActiveModeTyped<FMaxNavMode>(FMaxNavMode::Id))
	{
		Mode->Refresh(bGraphChanged);
	}
	GEditor->RedrawLevelEditingViewports();
}
} // namespace

void UMaxNavEditorTools::Startup()
{
	if (!IsRunningCommandlet())
	{
		FEditorModeRegistry::Get().RegisterMode<FMaxNavMode>(FMaxNavMode::Id, LOCTEXT("Name", "Max Navigation"),
		                                                     FSlateIcon(FAppStyle::GetAppStyleSetName(), "ClassIcon.NavMeshBoundsVolume"), true, 560);
	}
}

void UMaxNavEditorTools::Shutdown()
{
	Picks.Reset();
	if (!IsRunningCommandlet())
	{
		FEditorModeRegistry::Get().UnregisterMode(FMaxNavMode::Id);
	}
}

void UMaxNavEditorTools::RegisterMenus()
{
	auto& Section = UToolMenus::Get()->ExtendMenu("LevelEditor.MainMenu.Tools")->FindOrAddSection("MaxNavigation");
	const auto CanOpen = FCanExecuteAction::CreateLambda([]() { return GEditor && !GEditor->PlayWorld; });
	const FUIAction Action(FExecuteAction::CreateStatic(&UMaxNavEditorTools::OpenMode), CanOpen);
	Section.AddMenuEntry("MaxNavigation", LOCTEXT("Name", "Max Navigation"), LOCTEXT("Hint", "Edit the level navigation graph"),
	                     FSlateIcon(FAppStyle::GetAppStyleSetName(), "ClassIcon.NavMeshBoundsVolume"), Action);
}

FText UMaxNavEditorTools::Review()
{
	const auto* World = GEditor ? GEditor->GetEditorWorldContext().World() : nullptr;
	if (!World)
	{
		return LOCTEXT("NoWorld", "No editor world.");
	}
	const auto* System = World->GetNavigationSystem();
	const auto* Graph = Level();
	FString Text = FString::Printf(TEXT("%s / %s / %d points"), *World->GetName(), *GetNameSafe(System), Graph ? Graph->NavigationPoints.Num() : 0);
	for (TActorIterator<ANavigationData> It(World); It; ++It)
	{
		const auto* Mesh = Cast<ARecastNavMesh>(*It);
		Text += FString::Printf(TEXT("\n%s / %s / %d tiles"), *It->GetName(), *It->GetConfig().Name.ToString(), Mesh ? Mesh->GetNumActiveTiles() : 0);
		if (!It->IsA<AMaxNavigationData>() && !It->HasAnyFlags(RF_Transient))
		{
			Text += TEXT("\nSaved provider retained. Review the map copy before replacing it and rebuilding paths.");
		}
	}
	if (Graph && !Cast<UMaxNavigationSystem>(System))
	{
		Text += TEXT("\nCheck Engine.NavigationSystemClassName in DefaultEngine.ini and the world override. Restart UE after configuration changes.");
	}
	return FText::FromString(Text);
}

FString UMaxNavEditorTools::ExportGraph()
{
	const auto* Source = Level();
	if (!Source)
	{
		return {};
	}
	FString Export;
	auto Append = [&](const UObject* Object)
	{
		Export += FString::Printf(TEXT("[%s %s]\n"), *Object->GetClass()->GetPathName(), *Object->GetName());
		for (TFieldIterator<FProperty> It(Object->GetClass()); It; ++It)
		{
			if (It->HasAnyPropertyFlags(CPF_Transient | CPF_Deprecated) || It->GetFName() == GET_MEMBER_NAME_CHECKED(UMaxNavigationSourceData, NavigationPoints))
			{
				continue;
			}
			FString Value;
			It->ExportText_InContainer(0, Value, Object, nullptr, const_cast<UObject*>(Object), PPF_None);
			Export += It->GetName() + TEXT("=") + Value + LINE_TERMINATOR;
		}
	};
	Append(Source);
	for (const auto& Node : Source->NavigationPoints)
	{
		if (Node)
		{
			Append(Node);
		}
	}
	const FString Folder = FPaths::ProjectSavedDir() / TEXT("MaxNavigation");
	IFileManager::Get().MakeDirectory(*Folder, true);
	const FString Path = Folder / (Source->GetLevel()->GetOutermost()->GetName().Replace(TEXT("/"), TEXT("_")) + TEXT("_") +
	    FDateTime::UtcNow().ToString(TEXT("%Y%m%d_%H%M%S")) + TEXT(".txt"));
	return FFileHelper::SaveStringToFile(Export, *Path, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM) ? Path : FString();
}

UMaxNavigationSourceData* UMaxNavEditorTools::Level()
{
	auto* World = GEditor && !GEditor->PlayWorld ? GEditor->GetEditorWorldContext().World() : nullptr;
	return World ? UMaxNavigationSourceData::FindOnLevel(World->GetCurrentLevel()) : nullptr;
}

void UMaxNavEditorTools::OpenMode()
{
	if (GEditor && !GEditor->PlayWorld)
	{
		GLevelEditorModeTools().ActivateMode(FMaxNavMode::Id);
	}
}

void UMaxNavEditorTools::CloseMode()
{
	GLevelEditorModeTools().DeactivateMode(FMaxNavMode::Id);
	Picks.Reset();
}

TArray<UMaxNavPointBase*> UMaxNavEditorTools::GetPoints()
{
	TArray<UMaxNavPointBase*> Result;
	if (const auto* Settings = Level())
	{
		Result.Append(Settings->NavigationPoints);
	}
	return Result;
}

TArray<UMaxNavPointBase*> UMaxNavEditorTools::Selection()
{
	TArray<UMaxNavPointBase*> Result;
	if (auto* Settings = Level())
	{
		for (const auto& Ref : Picks)
		{
			if (Ref.IsValid() && Settings->NavigationPoints.Contains(Ref.Get()))
			{
				Result.Add(Ref.Get());
			}
		}
	}
	return Result;
}

void UMaxNavEditorTools::SelectPoints(const TArray<UMaxNavPointBase*>& Points)
{
	Picks.Reset();
	for (auto* Point : Points)
	{
		Picks.AddUnique(Point);
	}
	RefreshMode(false);
}

UMaxNavPointBase* UMaxNavEditorTools::AddPoint(FVector Location)
{
	auto* World = GEditor && !GEditor->PlayWorld ? GEditor->GetEditorWorldContext().World() : nullptr;
	if (!World || !World->GetCurrentLevel() || Location.ContainsNaN())
	{
		return nullptr;
	}
	const FScopedTransaction Undo(LOCTEXT("Create", "Add navigation point"));
	auto* Settings = UMaxNavigationSourceData::Edit(*World->GetCurrentLevel());
	if (World->GetCurrentLevel() != World->PersistentLevel)
	{
		// The world must choose its navigation system before any streamed level is made visible.
		auto* Main = UMaxNavigationSourceData::Edit(*World->PersistentLevel);
		if (!Main->bIncludeStreamingLevels)
		{
			Main->Modify();
			Main->bIncludeStreamingLevels = true;
		}
	}
	TSet<FName> Names;
	const double Min = FMath::Square(GetDefault<UMaxNavProjectSettings>()->MinPointDistance);
	for (const UMaxNavPointBase* Existing : Settings->NavigationPoints)
	{
		if (FVector::DistSquared(Existing->Location, Location) < Min)
		{
			return nullptr;
		}
		Names.Add(Existing->Address);
	}
	Settings->Modify();
	auto* Point = NewObject<UMaxNavPointBase>(Settings, Settings->ResolvePointClass(ChosenClass.Get()), NAME_None, RF_Transactional);
	Point->Location = Location;
	Point->RefreshRegion(*Settings->GetWorld());
	Point->NodeId = FGuid::NewGuid();
	FString Prefix = Point->RegionName();
	Prefix.RemoveFromStart(TEXT("::"));
	Prefix.RemoveFromEnd(TEXT("::"));
	int32 I = 0;
	do
	{
		Point->Address = *FString::Printf(TEXT("::%s::AIN_User_%04d"), *Prefix, ++I);
	} while (Names.Contains(Point->Address));

	Settings->NavigationPoints.Add(Point);
	if (Settings->NavigationPoints.Num() == 1 && !Cast<UMaxNavigationSystem>(World->GetNavigationSystem()))
	{
		UE_LOG(LogTemp, Display, TEXT("MaxNavigation %s"), *Review().ToString());
	}
	MaxNavEditing::UpdateAnchors(*Settings);
	MaxNavEditing::Rebuild(*Settings, {Point}, false, false);
	Picks = {Point};
	RefreshMode();
	return Point;
}

bool UMaxNavEditorTools::MovePoint(UMaxNavPointBase* Point, FVector Location)
{
	auto* Settings = Level();
	if (!Settings || !IsValid(Point) || !Settings->NavigationPoints.Contains(Point) || Location.ContainsNaN())
	{
		return false;
	}
	const FScopedTransaction Undo(LOCTEXT("Move", "Move navigation point"));
	Point->Modify();
	Point->Location = Location;
	MaxNavEditing::Moved(*Settings, {Point});
	RefreshMode();
	return true;
}

bool UMaxNavEditorTools::ConnectPoints(UMaxNavPointBase* From, UMaxNavPointBase* To, bool bBothWays, bool bRemove)
{
	auto* Settings = Level();
	if (!Settings || !IsValid(From) || !IsValid(To) || From == To || !Settings->NavigationPoints.Contains(From) || !Settings->NavigationPoints.Contains(To))
	{
		return false;
	}
	const FScopedTransaction Undo(LOCTEXT("Manual", "Edit navigation links"));
	auto Apply = [bRemove](UMaxNavPointBase* A, UMaxNavPointBase* B)
	{
		A->Modify();
		if (bRemove)
		{
			A->Links.Remove(B);
		}
		else
		{
			A->Links.AddUnique(B);
		}
	};
	Apply(From, To);
	if (bBothWays)
	{
		Apply(To, From);
	}
	RefreshMode();
	return true;
}

int32 UMaxNavEditorTools::CalculateLinks(bool bAllPoints, bool bPreview)
{
	auto* Settings = Level();
	if (!Settings)
	{
		return -1;
	}
	const FScopedTransaction Undo(LOCTEXT("Recalculate", "Recalculate navigation links"), !bPreview);
	const int32 Count = MaxNavEditing::Rebuild(*Settings, Selection(), bAllPoints, bPreview);
	RefreshMode();
	return Count;
}

int32 UMaxNavEditorTools::DeletePoints()
{
	auto* Settings = Level();
	auto Points = Selection();
	Points.RemoveAll([](auto* Point)
	                 { return !Point->bAIN; });
	if (!Settings || Points.IsEmpty())
	{
		return 0;
	}
	const FScopedTransaction Undo(LOCTEXT("Delete", "Delete navigation points"));
	Settings->Modify();
	for (UMaxNavPointBase* Point : Points)
	{
		Settings->NavigationPoints.Remove(Point);
		Settings->Transitions.RemoveAll([Point](const auto& T)
		                                { return T.Point == Point->NodeId; });
	}
	for (UMaxNavPointBase* Node : Settings->NavigationPoints)
	{
		auto Removed = [&](const auto& Ref)
		{ return Points.Contains(Ref.Get()); };
		if (Node->Links.ContainsByPredicate(Removed))
		{
			Node->Modify();
			Node->Links.RemoveAll(Removed);
		}
	}
	MaxNavEditing::UpdateAnchors(*Settings);
	Picks.Reset();
	RefreshMode();
	return Points.Num();
}

bool UMaxNavEditorTools::AddComparisonBounds()
{
	using namespace MaxNavEditing;
	auto* N = Level();
	auto* W = N ? N->GetWorld() : nullptr;
	auto* Nav = W ? FNavigationSystem::GetCurrent<UNavigationSystemV1>(W) : nullptr;
	if (!N || !Nav || Nav->IsNavigationBuildingLocked() || TActorIterator<ANavMeshBoundsVolume>(W))
	{
		return false;
	}
	FBox Box(ForceInit);
	for (FPoint* P : N->NavigationPoints)
	{
		if (IsValid(P))
		{
			Box += P->Location;
		}
	}
	if (!Box.IsValid)
	{
		return false;
	}
	FActorSpawnParameters Args;
	Args.ObjectFlags = RF_Transient;
	auto* V = W->SpawnActor<ANavMeshBoundsVolume>(ANavMeshBoundsVolume::StaticClass(), FTransform::Identity, Args);
	if (!V)
	{
		return false;
	}
	const FVector Size = Box.GetSize() + FVector(400, 400, 500);
	auto* Builder = NewObject<UCubeBuilder>();
	Builder->X = Size.X;
	Builder->Y = Size.Y;
	Builder->Z = Size.Z;
	UActorFactory::CreateBrushForVolumeActor(V, Builder);
	V->SetActorLocation(Box.GetCenter() + FVector(0, 0, 50));
	N->NavigationMode = EMaxRouteMode::Hybrid;
	Nav->OnNavigationBoundsUpdated(V);
	Nav->Build();
	for (TActorIterator<ARecastNavMesh> It(W); It; ++It)
	{
		UE_LOG(LogTemp, Display, TEXT("MaxAIN Recast active=%d pool=%d memory=%u bytes"), It->GetNumActiveTiles(), It->GetNavMeshTilesCount(), It->LogMemUsed());
		return It->GetNumActiveTiles() > 0;
	}
	return false;
}

UClass* UMaxNavEditorTools::GetPointClass()
{
	const auto* Settings = Level();
	return Settings ? Settings->ResolvePointClass(ChosenClass.Get()) : nullptr;
}

void UMaxNavEditorTools::ChooseClass(const UClass* Type)
{
	ChosenClass = const_cast<UClass*>(Type);
}

bool UMaxNavEditorTools::CreateNamedTarget()
{
	auto* Settings = Level();
	auto Picked = Selection();
	if (!Settings || Picked.Num() != 1 || !Picked[0]->bAIN || Picked[0]->Address.IsNone())
	{
		return false;
	}
	auto* Node = Picked[0];
	if (Settings->NavigationPoints.ContainsByPredicate([Node](const auto& Other)
	                                                   { return Other && Other != Node && Other->Address == Node->Address; }))
	{
		return false;
	}
	UClass* Type = GetDefault<UMaxNavProjectSettings>()->WaypointClass.LoadSynchronous();
	if (!Type)
	{
		Type = Node->WaypointBase();
	}
	if (!Type || !Type->IsChildOf(Node->WaypointBase()) || Type->HasAnyClassFlags(CLASS_Abstract | CLASS_Deprecated | CLASS_NewerVersionExists))
	{
		return false;
	}
	const FScopedTransaction Undo(LOCTEXT("NameTarget", "Create named waypoint"));
	FActorSpawnParameters Params;
	Params.ObjectFlags = RF_Transactional;
	Params.OverrideLevel = Settings->GetLevel();
	Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
	auto* Target = Settings->GetWorld()->SpawnActor<AMaxNavWaypointBase>(Type, FTransform(Node->Rotation, Node->Location), Params);
	if (!Target)
	{
		return false;
	}
	Target->Modify();
	Target->Address = Node->Address;
	Target->SetActorLabel(Node->Address.ToString());
	Node->Modify();
	Node->Target = Target;
	Node->bAIN = false;
	Node->SynchronizeTarget(false);
	RefreshMode();
	return true;
}

void UMaxNavEditorTools::ChangeClass()
{
	auto* Settings = Level();
	auto Picked = Selection();
	UClass* Type = GetPointClass();
	if (!Settings || !Type || Picked.Num() != 1 || Picked[0]->GetClass() == Type)
	{
		return;
	}
	UMaxNavPointBase* Old = Picked[0];
	FString Lost;
	for (TFieldIterator<FProperty> It(Old->GetClass()); It; ++It)
	{
		auto* NewProperty = Type->FindPropertyByName(It->GetFName());
		if (It->HasAnyPropertyFlags(CPF_Edit) && (!NewProperty || !It->SameType(NewProperty) ||
		                                          It->HasAnyPropertyFlags(CPF_Transient | CPF_InstancedReference | CPF_ContainsInstancedReference)))
		{
			Lost += It->GetName() + TEXT("  ");
		}
	}
	if (!Lost.IsEmpty() && FMessageDialog::Open(EAppMsgType::YesNo, FText::Format(LOCTEXT("LoseFields", "Discard incompatible properties {0}?"), FText::FromString(Lost))) != EAppReturnType::Yes)
	{
		return;
	}
	const FScopedTransaction Undo(LOCTEXT("ChangeClass", "Change navigation point class"));
	const int32 Index = Settings->NavigationPoints.IndexOfByKey(Old);
	if (Index == INDEX_NONE)
	{
		return;
	}
	Settings->Modify();
	auto* Next = NewObject<UMaxNavPointBase>(Settings, Type, NAME_None, RF_Transactional);
	for (TFieldIterator<FProperty> It(Old->GetClass()); It; ++It)
	{
		auto* Dest = Type->FindPropertyByName(It->GetFName());
		if (Dest && It->SameType(Dest) && !It->HasAnyPropertyFlags(CPF_Transient | CPF_InstancedReference | CPF_ContainsInstancedReference))
		{
			Dest->CopyCompleteValue(Dest->ContainerPtrToValuePtr<void>(Next), It->ContainerPtrToValuePtr<void>(Old));
		}
	}
	Settings->NavigationPoints[Index] = Next;
	for (auto& P : Settings->NavigationPoints)
	{
		if (P->Links.Contains(Old))
		{
			P->Modify();
			for (auto& Link : P->Links)
			{
				if (Link == Old)
				{
					Link = Next;
				}
			}
		}
	}
	Settings->RefreshNavigationMetadata();
	Picks = {Next};
	RefreshMode();
}

#undef LOCTEXT_NAMESPACE
