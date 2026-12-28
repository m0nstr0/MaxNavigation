#pragma once

#include "Components/PrimitiveComponent.h"
#include "MaxNavPreviewComponent.generated.h"

/** Transient editor overlay. The render thread only reads geometry copied into its scene proxy. */
UCLASS(Transient)
class UMaxNavPreviewComponent final : public UPrimitiveComponent
{
	GENERATED_BODY()

public:
	/** Attach only while a level viewport requests the navigation show flag. */
	static bool UpdatePreview(float DeltaSeconds);
	static void RemovePreview();

	virtual FBoxSphereBounds CalcBounds(const FTransform& LocalToWorld) const override;
	virtual FPrimitiveSceneProxy* CreateSceneProxy() override;

	FVector Eye = FVector::ZeroVector;
};
