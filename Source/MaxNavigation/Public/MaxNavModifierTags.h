#pragma once

#include "CoreMinimal.h"

namespace MaxNavModifierTags
{
/**
 * Opt a USphereComponent into a centerline test on the waypoint graph. The authored
 * radius already includes clearance. Ordinary obstacles retain agent expansion.
 * Set before registration. Recast still receives the standard UE modifier.
 */
inline const FName CenterlineSphere(TEXT("MaxNavigation.CenterlineSphere"));
}
