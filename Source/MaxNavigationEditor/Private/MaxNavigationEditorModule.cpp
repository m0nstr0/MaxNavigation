#include "MaxNavEditorTools.h"
#include "MaxNavPreviewComponent.h"
#include "Containers/Ticker.h"
#include "Modules/ModuleManager.h"
#include "ToolMenus.h"

/** Installs authoring tools for projects using UMaxNavigationSourceData. */
class FMaxNavigationEditorModule final : public IModuleInterface
{
	FTSTicker::FDelegateHandle PreviewTick;

public:
	virtual void StartupModule() override
	{
		UMaxNavEditorTools::Startup();
		if (!IsRunningCommandlet())
		{
			PreviewTick = FTSTicker::GetCoreTicker().AddTicker(FTickerDelegate::CreateStatic(&UMaxNavPreviewComponent::UpdatePreview), .2f);
			UToolMenus::RegisterStartupCallback(FSimpleMulticastDelegate::FDelegate::CreateRaw(this, &FMaxNavigationEditorModule::Menus));
		}
	}

	void Menus()
	{
		FToolMenuOwnerScoped Owner(this);
		UMaxNavEditorTools::RegisterMenus();
	}

	virtual void ShutdownModule() override
	{
		FTSTicker::GetCoreTicker().RemoveTicker(PreviewTick);
		UMaxNavPreviewComponent::RemovePreview();
		UToolMenus::UnRegisterStartupCallback(this);
		UToolMenus::UnregisterOwner(this);
		UMaxNavEditorTools::Shutdown();
	}
};

IMPLEMENT_MODULE(FMaxNavigationEditorModule, MaxNavigationEditor)
