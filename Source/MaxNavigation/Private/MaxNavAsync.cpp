#include "MaxNavAsync.h"
#include "MaxNavLevel.h"
#include "MaxNavObstacles.h"
#include "Async/Async.h"
#include "Engine/Level.h"
#include "Engine/World.h"

namespace
{
uint32 RevisionFor(const UWorld* World)
{
	const auto* Areas = World->GetSubsystem<UMaxNavObstacleSubsystem>();
	return Areas ? Areas->Revision() : 0;
}
} // namespace

bool FMaxNavSnapshot::Capture(const AMaxNavWorldSettings& Source)
{
	check(IsInGameThread());
	Graph = {};
	Keys.Reset();
	const auto& Points = Source.NavigationPoints;
	Graph.Nodes.resize(Points.Num());
	TMap<const UMaxNavPointBase*, int32> Index;
	TSet<FGuid> Used;
	for (const auto& Point : Points)
	{
		if (!IsValid(Point) || !Point->NodeId.IsValid() || Used.Contains(Point->NodeId) || Point->Location.ContainsNaN())
		{
			return false;
		}
		Used.Add(Point->NodeId);
		Index.Add(Point.Get(), Keys.Add(Point->NodeId));
	}
	const auto* Areas = Source.GetWorld()->GetSubsystem<UMaxNavObstacleSubsystem>();
	AreaRevision = RevisionFor(Source.GetWorld());
	for (int32 I = 0; I < Points.Num(); ++I)
	{
		auto& Node = Graph.Nodes[I];
		const FVector Position = Points[I]->Location;
		Node.Feet = {Position.X, Position.Y, Position.Z};
		for (const auto& To : Points[I]->Links)
		{
			const auto* Destination = Index.Find(To.Get());
			if (!Destination || *Destination == I)
			{
				return false;
			}
			double Extra = 0.;
			const bool Closed = Areas && Areas->Test(Position, To->Location, false, &Extra);
			Node.Edges.push_back({*Destination, Closed ? 1 : 0, 0, Extra});
		}
	}
	Graph.Index();
	return true;
}

void UMaxNavAsync::Initialize(FSubsystemCollectionBase& Collection)
{
	Super::Initialize(Collection);
	Collection.InitializeDependency<UMaxNavObstacleSubsystem>();
	Unload = FWorldDelegates::LevelRemovedFromWorld.AddUObject(this, &UMaxNavAsync::OnUnload);
}

void UMaxNavAsync::Deinitialize()
{
	bClosing = true;
	FWorldDelegates::LevelRemovedFromWorld.Remove(Unload);
	OnUnload(nullptr, GetWorld());
	Super::Deinitialize();
}

void UMaxNavAsync::OnUnload(ULevel* Level, UWorld* World)
{
	if (World != GetWorld())
	{
		return;
	}
	auto Matches = [Level](const auto& Source)
	{
		return !Level || !Source.IsValid() || Source->GetLevel() == Level;
	};
	for (auto It = Snapshots.CreateIterator(); It; ++It)
	{
		if (Matches(It.Key()))
		{
			It.RemoveCurrent();
		}
	}
	TArray<uint64> Tokens;
	for (const auto& Pair : Pending)
	{
		if (Matches(Pair.Value.Source))
		{
			Tokens.Add(Pair.Key);
		}
	}
	for (auto Token : Tokens)
	{
		Cancel(Token);
	}
}

void UMaxNavAsync::Invalidate(AMaxNavWorldSettings& Level)
{
	check(IsInGameThread());
	Snapshots.Remove(&Level);
}

uint64 UMaxNavAsync::Request(AMaxNavWorldSettings* Level, FGuid From, FGuid To, FOnReady Callback)
{
	check(IsInGameThread());
	if (bClosing || !Callback || !IsValid(Level) || Level->GetWorld() != GetWorld() || !From.IsValid() || !To.IsValid())
	{
		return 0;
	}
	const uint64 Token = ++LastToken;
	Pending.Add(Token, FPending{Level, From, To, MoveTemp(Callback)});
	Dispatch(Token);
	return Token;
}

void UMaxNavAsync::Cancel(uint64 Token)
{
	check(IsInGameThread());
	FPending Item;
	if (Pending.RemoveAndCopyValue(Token, Item))
	{
		Item.Callback({Token, EMaxNavCompletion::Cancelled});
	}
}

void UMaxNavAsync::Dispatch(uint64 Token)
{
	auto& Item = Pending.FindChecked(Token);
	auto* Source = Item.Source.Get();
	if (!Source)
	{
		Cancel(Token);
		return;
	}
	FView& Cached = Snapshots.FindOrAdd(Source);
	if (!Cached || Cached->AreaRevision != RevisionFor(GetWorld()))
	{
		auto Next = MakeShared<FMaxNavSnapshot, ESPMode::ThreadSafe>();
		if (!Next->Capture(*Source))
		{
			FOnReady Failed = MoveTemp(Item.Callback);
			Pending.Remove(Token);
			Failed({Token, EMaxNavCompletion::Unreachable});
			return;
		}
		Next->Generation = ++Generation;
		Cached = Next;
	}
	const int32 Start = Cached->Keys.IndexOfByKey(Item.From);
	const int32 End = Cached->Keys.IndexOfByKey(Item.To);
	Async(EAsyncExecution::ThreadPool, [Weak = TWeakObjectPtr<UMaxNavAsync>(this), View = Cached, Token, Start, End]()
	      {
        const auto Result=View->Graph.Search(Start,End);
        FMaxNavAnswer Answer;
        Answer.MoveId=Token;
        Answer.Cost=Result.Cost;
        Answer.Status=Result.Status==MaxAIN::EResult::Complete ? EMaxNavCompletion::Complete :
            Result.Status==MaxAIN::EResult::Partial ? EMaxNavCompletion::Partial : EMaxNavCompletion::Unreachable;
        for (auto I:Result.Nodes)
        {
            Answer.Chain.Add(View->Keys[I]);
        }
        AsyncTask(ENamedThreads::GameThread,[Weak,Answer=MoveTemp(Answer),GenerationId=View->Generation]() mutable
        {
            if (auto* Service=Weak.Get())
            {
                Service->Deliver(MoveTemp(Answer),GenerationId);
            }
        }); });
}

void UMaxNavAsync::Deliver(FMaxNavAnswer Answer, uint64 Revision)
{
	check(IsInGameThread());
	const uint64 Token = Answer.MoveId;
	auto* Item = Pending.Find(Token);
	if (!Item)
	{
		return;
	}
	if (!Item->Source.IsValid())
	{
		Cancel(Token);
		return;
	}
	const auto Current = Snapshots.FindRef(Item->Source);
	if (!Current || Current->Generation != Revision || Current->AreaRevision != RevisionFor(GetWorld()))
	{
		if (++Item->Retries <= 3)
		{
			Dispatch(Token);
			return;
		}
		Answer = {Token, EMaxNavCompletion::Superseded};
	}
	auto Callback = MoveTemp(Item->Callback);
	Pending.Remove(Token);
	Callback(MoveTemp(Answer));
}
