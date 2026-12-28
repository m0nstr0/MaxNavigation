#include "MaxDynamicObstacleComponent.h"
#include "MaxNavObstacles.h"
#include "NavAreas/NavArea_Null.h"
#include "Components/BoxComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/World.h"

UMaxDynamicObstacleComponent::UMaxDynamicObstacleComponent()
{
	PrimaryComponentTick.bCanEverTick = true;
	PrimaryComponentTick.TickInterval = .2f;
	PrimaryComponentTick.bStartWithTickEnabled = false;
}

void UMaxDynamicObstacleComponent::BeginPlay()
{
	Super::BeginPlay();
	SetComponentTickEnabled(Policy != EMaxObstaclePolicy::Exclude);
}

void UMaxDynamicObstacleComponent::DropShape()
{
	if (Shape)
	{
		Shape->DestroyComponent();
		Shape = nullptr;
	}
}

void UMaxDynamicObstacleComponent::EndPlay(const EEndPlayReason::Type Reason)
{
	DropShape();
	Super::EndPlay(Reason);
}

void UMaxDynamicObstacleComponent::TickComponent(float Delta, ELevelTick Type, FActorComponentTickFunction* Function)
{
	Super::TickComponent(Delta, Type, Function);
	if (Policy == EMaxObstaclePolicy::Exclude || GetOwner()->IsHidden() ||
	    (Policy == EMaxObstaclePolicy::Auto && !AllowsAutomaticUpdate()))
	{
		DropShape();
		return;
	}
	FBox Bounds(ForceInit);
	TInlineComponentArray<UStaticMeshComponent*> Parts(GetOwner());
	for (auto* Part : Parts)
	{
		if (Part->IsRegistered() && Part->IsQueryCollisionEnabled() && Part->GetCollisionResponseToChannel(ECC_Pawn) == ECR_Block)
		{
			Bounds += Part->Bounds.GetBox();
		}
	}
	const FVector Size = Bounds.GetSize();
	if (!Bounds.IsValid || (Policy == EMaxObstaclePolicy::Auto && (Size.Z < MinimumHeight || FMath::Max(Size.X, Size.Y) < MinimumWidth)))
	{
		DropShape();
		return;
	}
	if (!LastBounds.IsValid || !LastBounds.Min.Equals(Bounds.Min, 3.) || !LastBounds.Max.Equals(Bounds.Max, 3.))
	{
		LastBounds = Bounds;
		DropShape();
		return;
	}
	if (!Shape)
	{
		Shape = NewObject<UBoxComponent>(GetOwner(), NAME_None, RF_Transient);
		Shape->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		Shape->SetGenerateOverlapEvents(false);
		Shape->SetWorldLocation(Bounds.GetCenter());
		Shape->InitBoxExtent(Bounds.GetExtent().ComponentMax(FVector(1.)));
		Shape->bDynamicObstacle = true;
		Shape->SetAreaClassOverride(UNavArea_Null::StaticClass());
		Shape->SetCanEverAffectNavigation(true);
		Shape->RegisterComponent();
		if (auto* Subsystem = GetWorld()->GetSubsystem<UMaxNavObstacleSubsystem>())
		{
			Subsystem->RegisterShape(Shape);
		}
	}
}
