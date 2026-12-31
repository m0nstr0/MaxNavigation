#include "MaxNavLevel.h"
#include "Engine/Level.h"
#include "Engine/World.h"
#include "MaxNavProjectSettings.h"
#include "Components/BrushComponent.h"
#if WITH_EDITOR
#include "EngineUtils.h"
#include "MaxNavigationData.h"

void UMaxNavigationSourceData::PostEditChangeProperty(FPropertyChangedEvent& Event)
{
	Super::PostEditChangeProperty(Event);
	const FName Member = Event.GetMemberPropertyName();
	if (Member != GET_MEMBER_NAME_CHECKED(UMaxNavigationSourceData, NavigationMode) &&
		Member != GET_MEMBER_NAME_CHECKED(UMaxNavigationSourceData, HybridPriority))
	{
		return;
	}
	// This also covers Details and Python without an active FMaxNavMode.
	if (UWorld* World = GetWorld(); World && Find(World) == this)
	{
		for (TActorIterator<AMaxNavigationData> It(World); It; ++It)
		{
			It->RefreshGraph(true);
		}
	}
}
#endif

bool UMaxNavPointBase::CanConnect_Implementation(const UMaxNavPointBase* Other) const
{
	return Other && Other != this;
}

AMaxNavigationVolume::AMaxNavigationVolume()
{
	GetBrushComponent()->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	GetBrushComponent()->SetCanEverAffectNavigation(false);
}

UClass* UMaxNavigationSourceData::ResolvePointClass(UClass* Preferred) const
{
	UClass* Type = Preferred ? Preferred : GetDefault<UMaxNavProjectSettings>()->PointClass.LoadSynchronous();
	if (Type && Type->IsChildOf(PointBase()) && !Type->HasAnyClassFlags(CLASS_Abstract | CLASS_Deprecated | CLASS_NewerVersionExists))
	{
		return Type;
	}
	return PointBase();
}


ULevel* UMaxNavigationSourceData::GetLevel() const
{
	return Cast<ULevel>(GetOuter());
}

UWorld* UMaxNavigationSourceData::GetWorld() const
{
	const ULevel* Level = GetLevel();
	return Level ? Level->GetWorld() : nullptr;
}

UMaxNavigationSourceData* UMaxNavigationSourceData::Find(const UWorld* World)
{
	return FindOnLevel(World ? World->PersistentLevel.Get() : nullptr);
}

UMaxNavigationSourceData* UMaxNavigationSourceData::FindOnLevel(ULevel* Level)
{
	return Level ? Cast<UMaxNavigationSourceData>(Level->GetAssetUserDataOfClass(StaticClass())) : nullptr;
}

UMaxNavigationSourceData* UMaxNavigationSourceData::Edit(ULevel& Level, UClass* SourceClass)
{
	if (auto* Existing = FindOnLevel(&Level))
	{
		return Existing;
	}
	if (!SourceClass)
	{
		SourceClass = GetDefault<UMaxNavProjectSettings>()->SourceClass.LoadSynchronous();
	}
	if (!SourceClass || !SourceClass->IsChildOf(StaticClass()) || SourceClass->HasAnyClassFlags(CLASS_Abstract | CLASS_Deprecated))
	{
		SourceClass = StaticClass();
	}
	Level.Modify();
	auto* Data = NewObject<UMaxNavigationSourceData>(&Level, SourceClass, NAME_None, RF_Transactional);
	Level.AddAssetUserData(Data);
	return Data;
}
