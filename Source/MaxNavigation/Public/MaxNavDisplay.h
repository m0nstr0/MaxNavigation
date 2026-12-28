#pragma once

#include "CoreMinimal.h"

/** Shared debug geometry, in world centimetres. Consume lines synchronously on the game thread. */
namespace MaxNavDisplay
{
using FLine = TFunctionRef<void(FVector From, FVector To, FLinearColor Colour, bool bDirectional)>;

/** Apply the same floor, distance and problem filters to the editor and the game. */
MAXNAVIGATION_API void Visit(UWorld& World, FVector Eye, FLine Line);
}
