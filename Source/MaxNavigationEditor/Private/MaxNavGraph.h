#pragma once

#include "MaxNavLevel.h"

class UMaxNavigationSourceData;

namespace MaxNavEditing
{
using FPoint = UMaxNavPointBase;
using FNodes = TArray<TObjectPtr<FPoint>>;
using FEdge = TPair<FPoint*, FPoint*>;

void UpdateAnchors(UMaxNavigationSourceData& Settings);

/** Sync named targets moved with the normal UE actor tools. */
void SyncTargets(UMaxNavigationSourceData& Settings);

/** Evaluate just the existing directed edges for the viewport. Never modifies the graph. */
void Inspect(UMaxNavigationSourceData& Settings, TSet<FEdge>& Invalid);

/** Rebuild all or incident connections. Replace even manual links within the requested scope. Commit only after the cancellable pass. */
int32 Rebuild(UMaxNavigationSourceData& Settings, const TArray<FPoint*>& Selection, bool bAll, bool bPreview);

/** Finish a position edit inside the caller's transaction. */
void Moved(UMaxNavigationSourceData& Settings, const TArray<FPoint*>& Selection);
} // namespace MaxNavEditing
