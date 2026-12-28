#include "MaxNavLevel.h"
#include "MaxNavProjectSettings.h"
#include "Components/BrushComponent.h"

bool UMaxNavPointBase::CanConnect_Implementation(const UMaxNavPointBase* Other) const
{
	return Other && Other != this;
}

UClass* AMaxNavWorldSettings::ResolvePointClass(UClass* Preferred) const
{
	UClass* Type = Preferred ? Preferred : GetDefault<UMaxNavProjectSettings>()->PointClass.LoadSynchronous();
	if (Type && Type->IsChildOf(PointBase()) && !Type->HasAnyClassFlags(CLASS_Abstract | CLASS_Deprecated | CLASS_NewerVersionExists))
	{
		return Type;
	}
	return PointBase();
}

AMaxNavigationVolume::AMaxNavigationVolume()
{
	GetBrushComponent()->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	GetBrushComponent()->SetCanEverAffectNavigation(false);
}
