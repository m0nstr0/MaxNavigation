#pragma once

#include "Features/IModularFeatures.h"
#include "Insights/ITimingViewExtender.h"
#include "Insights/ITimingViewSession.h"
#include "Insights/ViewModels/TimingEvent.h"
#include "Insights/ViewModels/TimingEventSearch.h"
#include "Insights/ViewModels/TimingEventsTrack.h"
#include "Insights/ViewModels/TimingTrackViewport.h"
#include "Insights/ViewModels/TooltipDrawState.h"
#include "Modules/ModuleManager.h"
#include "Trace/Analyzer.h"
#include "TraceServices/Model/AnalysisSession.h"
#include "TraceServices/ModuleService.h"

namespace MaxTrace
{
namespace Timing = UE::Insights::Timing;

/** Times are trace seconds. Only copied data crosses the analysis/UI thread boundary. */
struct FEntry
{
	double Start = 0;
	double End = 0;
	FString Label;
	uint32 Depth = 0;
};

/** A session owns the provider and its single append-only writer. */
struct FStore final : TraceServices::IProvider
{
	TArray<FEntry> Events;
	TMap<uint64, uint32> Rows;
};

template <bool IsAI>
class TReader final : public UE::Trace::IAnalyzer
{
public:
	TReader(TraceServices::IAnalysisSession& InSession, FStore& InStore) : Session(InSession), Store(InStore)
	{
	}

	virtual void OnAnalysisBegin(const FOnAnalysisContext& Context) override
	{
		Context.InterfaceBuilder.RouteEvent(1, IsAI ? "MaxAI" : "MaxNavigation", IsAI ? "Decision" : "Route");
	}

	virtual bool OnEvent(uint16 Id, EStyle Style, const FOnEventContext& Context) override
	{
		const auto& Data = Context.EventData;
		const uint32 World = uint32(Data.GetValue<uint64>("World"));
		const uint32 Agent = uint32(Data.GetValue<uint64>("Agent"));
		const uint32 Move = Data.GetValue<uint32>("Move");
		FEntry Entry;
		Entry.Start = Context.EventTime.AsSeconds(Data.GetValue<uint64>("Cycle"));
		Entry.Label = FString::Printf(TEXT("W%u Agent %u Move %u  "), World, Agent, Move);
		if constexpr (IsAI)
		{
			FString Reason;
			Data.GetString("Reason", Reason);
			Entry.Label += FString::Printf(TEXT("%s  game %.3fs"), *Reason, Data.GetValue<double>("GameSeconds"));
			Entry.End = Entry.Start;
		}
		else
		{
			Entry.End = Context.EventTime.AsSeconds(Data.GetValue<uint64>("EndCycle"));
			Entry.Label += FString::Printf(TEXT("#%u %s %s (%u)"), Data.GetValue<uint32>("Attempt"),
			                               Data.GetValue<uint8>("Provider") ? TEXT("Recast") : TEXT("Waypoints"),
			                               Data.GetValue<uint8>("Complete") ? TEXT("complete") : TEXT("incomplete"), Data.GetValue<uint32>("Count"));
		}
		TraceServices::FAnalysisSessionEditScope Lock(Session);
		Entry.Depth = Store.Rows.FindOrAdd((uint64(World) << 32) | Agent, Store.Rows.Num());
		Store.Events.Add(MoveTemp(Entry));
		return true;
	}

private:
	TraceServices::IAnalysisSession& Session;
	FStore& Store;
};

class FTrack final : public FTimingEventsTrack
{
public:
	explicit FTrack(const TCHAR* Title) : FTimingEventsTrack(FString(Title))
	{
	}

	void Append(const TArray<FEntry>& Entries)
	{
		if (Entries.Num() > Rows.Num())
		{
			Rows.Append(Entries.GetData() + Rows.Num(), Entries.Num() - Rows.Num());
			SetDirtyFlag();
		}
	}

	virtual void BuildDrawState(ITimingEventsTrackDrawStateBuilder& Builder, const ITimingTrackUpdateContext& Context) override
	{
		const auto& Visible = Context.GetViewport();
		for (const auto& Row : Rows)
		{
			if (Row.End >= Visible.GetStartTime() && Row.Start <= Visible.GetEndTime())
			{
				Builder.AddEvent(Row.Start, Row.End, Row.Depth, *Row.Label, Row.Depth);
			}
		}
	}

	virtual const TSharedPtr<const ITimingEvent> SearchEvent(const FTimingEventSearchParameters& Query) const override
	{
		for (const auto& Row : Rows)
		{
			if (Row.End >= Query.StartTime && Row.Start <= Query.EndTime && Query.EventFilter(Row.Start, Row.End, Row.Depth))
			{
				Query.EventMatched(Row.Start, Row.End, Row.Depth);
				return MakeShared<FTimingEvent>(AsShared(), Row.Start, Row.End, Row.Depth, Row.Depth);
			}
		}
		return nullptr;
	}

	virtual void InitTooltip(FTooltipDrawState& Tooltip, const ITimingEvent& Selected) const override
	{
		Tooltip.ResetContent();
		for (const auto& Row : Rows)
		{
			if (Row.Depth == Selected.GetDepth() && Row.Start == Selected.GetStartTime())
			{
				Tooltip.AddTitle(Row.Label);
				if (Row.End > Row.Start)
				{
					Tooltip.AddNameValueTextLine(TEXT("CPU"), FString::Printf(TEXT("%.3f ms"), (Row.End - Row.Start) * 1000.));
				}
				break;
			}
		}
		Tooltip.UpdateLayout();
	}

private:
	TArray<FEntry> Rows;
};

/** Independent module instances share a display contract, never gameplay objects. */
template <bool IsAI>
class TModule : public IModuleInterface, public TraceServices::IModule, public Timing::ITimingViewExtender
{
	const TCHAR* Title() const
	{
		return IsAI ? TEXT("MaxAI") : TEXT("MaxNavigation");
	}

	virtual void StartupModule() override
	{
		auto& Features = IModularFeatures::Get();
		Features.RegisterModularFeature(TraceServices::ModuleFeatureName, static_cast<TraceServices::IModule*>(this));
		Features.RegisterModularFeature(Timing::TimingViewExtenderFeatureName, static_cast<Timing::ITimingViewExtender*>(this));
	}

	virtual void ShutdownModule() override
	{
		auto& Features = IModularFeatures::Get();
		Features.UnregisterModularFeature(Timing::TimingViewExtenderFeatureName, static_cast<Timing::ITimingViewExtender*>(this));
		Features.UnregisterModularFeature(TraceServices::ModuleFeatureName, static_cast<TraceServices::IModule*>(this));
		Tracks.Reset();
	}

	virtual void GetModuleInfo(TraceServices::FModuleInfo& Info) override
	{
		Info.Name = FName(Title());
		Info.DisplayName = Title();
	}

	virtual void GetLoggers(TArray<const TCHAR*>& Loggers) override
	{
		Loggers.Add(Title());
	}

	virtual void OnAnalysisBegin(TraceServices::IAnalysisSession& Session) override
	{
		auto Store = MakeShared<FStore>();
		Session.AddProvider(FName(Title()), Store);
		Session.AddAnalyzer(new TReader<IsAI>(Session, *Store));
	}

	virtual void OnBeginSession(Timing::ITimingViewSession& Session) override
	{
		Tracks.Remove(&Session);
	}

	virtual void OnEndSession(Timing::ITimingViewSession& Session) override
	{
		Tracks.Remove(&Session);
	}

	virtual void Tick(const Timing::FTimingViewExtenderTickParams& Params) override
	{
		if (!Params.AnalysisSession)
		{
			return;
		}
		TraceServices::FAnalysisSessionReadScope Read(*Params.AnalysisSession);
		const auto* Store = Params.AnalysisSession->ReadProvider<FStore>(FName(Title()));
		if (Store && !Store->Events.IsEmpty())
		{
			auto& Track = Tracks.FindOrAdd(&Params.Session);
			if (!Track)
			{
				Track = MakeShared<FTrack>(Title());
				Params.Session.AddScrollableTrack(Track);
			}
			Track->Append(Store->Events);
		}
	}

	TMap<Timing::ITimingViewSession*, TSharedPtr<FTrack>> Tracks;
};
} // namespace MaxTrace
