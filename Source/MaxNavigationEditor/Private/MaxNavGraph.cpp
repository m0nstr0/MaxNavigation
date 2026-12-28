#include "MaxNavGraph.h"
#include "MaxNavProjectSettings.h"
#include "Engine/World.h"

namespace MaxNavEditing
{
void UpdateAnchors(UMaxNavigationSourceData& Settings)
{
	Settings.RefreshNavigationMetadata();
}

void SyncTargets(UMaxNavigationSourceData& Settings)
{
	for (FPoint* Node : Settings.NavigationPoints)
	{
		if (IsValid(Node) && IsValid(Node->Target))
		{
			const auto* P = Node->Target.Get();
			if (Node->Location != P->GetActorLocation() || Node->Rotation != P->GetActorRotation() || Node->Address != P->Address)
			{
				Node->Modify();
				Node->Location = P->GetActorLocation();
				Node->Rotation = P->GetActorRotation();
				Node->Address = P->Address;
				Node->SynchronizeTarget(true);
			}
		}
	}
}

void Moved(UMaxNavigationSourceData& Settings, const TArray<FPoint*>& Selection)
{
	for (FPoint* Node : Selection)
	{
		Node->Modify();
		Node->RefreshRegion(*Settings.GetWorld());
		if (auto* Target = Node->Target.Get(); IsValid(Target))
		{
			Target->Modify();
			Target->SetActorLocation(Node->Location);
			Node->SynchronizeTarget(false);
		}
	}
	UpdateAnchors(Settings);
	if (GetDefault<UMaxNavProjectSettings>()->bRecalculateAfterMove)
	{
		Rebuild(Settings, Selection, false, false);
	}
}
} // namespace MaxNavEditing
