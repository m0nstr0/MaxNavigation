#include "MaxNavigationTraceTrack.h"
#include "Misc/AutomationTest.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "TraceServices/AnalysisService.h"
#include "TraceServices/ModuleService.h"
#include "TraceServices/ITraceServicesModule.h"

#if WITH_DEV_AUTOMATION_TESTS
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FMaxNavigationTraceReplayTest, "Max.Trace.Replay.MaxNavigation", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FMaxNavigationTraceReplayTest::RunTest(const FString& Params)
{
	FString File;
	if (!FParse::Value(FCommandLine::Get(), TEXT("MaxTraceCheck="), File))
	{
		AddInfo(TEXT("External fixture required: -MaxTraceCheck=path.utrace"));
		return true;
	}
	auto& Module = FModuleManager::LoadModuleChecked<ITraceServicesModule>("TraceServices");
	// Read only the relevant providers. Editor traces can start midway through
	// memory tracking and do not carry initial allocation/tag state.
	auto Modules = Module.GetModuleService();
	const FName Memory(TEXT("TraceModule_Memory"));
	TArray<TraceServices::FModuleInfo> Enabled;
	Modules->GetEnabledModules(Enabled);
	const bool bMemoryEnabled = Enabled.ContainsByPredicate([Memory](const auto& Info) { return Info.Name == Memory; });
	if (bMemoryEnabled)
	{
		Modules->SetModuleEnabled(Memory, false);
	}
	// Analyze is synchronous. Restore the viewer configuration before making assertions.
	auto Session = Module.GetAnalysisService()->Analyze(*File);
	if (bMemoryEnabled)
	{
		Modules->SetModuleEnabled(Memory, true);
	}
	if (!Session)
	{
		AddError(TEXT("Cannot reopen navigation recording"));
		return false;
	}
	TraceServices::FAnalysisSessionReadScope Lock(*Session);
	const TCHAR* Name = TEXT("MaxNavigation");
	const auto* Store = Session->ReadProvider<MaxNavigationTrace::FStore>(FName(Name));
	if (!Store || Store->Events.IsEmpty())
	{
		AddError(FString::Printf(TEXT("Missing data for %s"), Name));
		return false;
	}
	auto Track = MakeShared<MaxNavigationTrace::FTrack>(Name);
	Track->Append(Store->Events);
	TSet<FString> Keys;
	for (const auto& Row : Store->Events)
	{
		const FString ID = Row.Label.Left(Row.Label.Find(TEXT("  ")));
		if (!ID.EndsWith(TEXT("Move 0")))
		{
			Keys.Add(ID);
		}
	}
	for (const FString& Key : Keys)
	{
		AddInfo(FString::Printf(TEXT("Trace key %s %s"), Name, *Key));
	}
	return TestTrue(TEXT("Tagged movement requests"), !Keys.IsEmpty());
}
#endif
