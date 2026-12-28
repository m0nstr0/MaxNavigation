#pragma once

#include "MaxDirectedGraph.h"
#include "Subsystems/WorldSubsystem.h"
#include "MaxNavAsync.generated.h"

class AMaxNavWorldSettings;

/** Final disposition of one exact directed subquery. Only Complete reaches the requested node. */
enum class EMaxNavCompletion : uint8
{
	Complete,
	Partial,
	Unreachable,
	Superseded,
	Cancelled
};

/** Contains no UObject pointers. It is safe for a worker to retain a read-only reference. */
struct MAXNAVIGATION_API FMaxNavSnapshot
{
	MaxAIN::FGraph Graph;
	TArray<FGuid> Keys;
	uint32 AreaRevision = 0;
	uint64 Generation = 0;

	/** Capture point locations, ordered edges and costs on the game thread. Reject damaged graphs. */
	bool Capture(const AMaxNavWorldSettings& Source);
};

/** Game-thread delivery for searches between exact level node IDs. Coordinates are world centimetres. */
struct MAXNAVIGATION_API FMaxNavAnswer
{
	uint64 MoveId = 0;
	EMaxNavCompletion Status = EMaxNavCompletion::Unreachable;
	TArray<FGuid> Chain;
	double Cost = 0.;
};

/**
 * Optional asynchronous graph-only provider. A game can continue to issue synchronous UE moves.
 * No worker references the world, a level, or a UObject. Cancellation and delivery run on the game thread.
 */
UCLASS()

class MAXNAVIGATION_API UMaxNavAsync : public UWorldSubsystem
{
	GENERATED_BODY()

public:
	using FOnReady = TFunction<void(FMaxNavAnswer)>;
	/** Returns a world-local token. Zero means that no request was accepted and no callback will fire. */
	uint64 Request(AMaxNavWorldSettings* Level, FGuid From, FGuid To, FOnReady Callback);

	/** Complete a live token as Cancelled once. Late worker results are discarded. */
	void Cancel(uint64 Token);

	/** Notify the service after changing the graph. Pending requests retry with the same token. */
	void Invalidate(AMaxNavWorldSettings& Level);

	virtual void Initialize(FSubsystemCollectionBase& Collection) override;
	virtual void Deinitialize() override;

private:
	struct FPending
	{
		TWeakObjectPtr<AMaxNavWorldSettings> Source;
		FGuid From;
		FGuid To;
		FOnReady Callback;
		int32 Retries = 0;
	};

	using FView = TSharedPtr<const FMaxNavSnapshot, ESPMode::ThreadSafe>;
	TMap<TWeakObjectPtr<AMaxNavWorldSettings>, FView> Snapshots;
	TMap<uint64, FPending> Pending;
	uint64 LastToken = 0;
	uint64 Generation = 0;
	FDelegateHandle Unload;
	bool bClosing = false;

	void Dispatch(uint64 Token);
	void Deliver(FMaxNavAnswer Answer, uint64 Revision);
	void OnUnload(ULevel* Level, UWorld* World);
};
