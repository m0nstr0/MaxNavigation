#include "MaxNavEditorTools.h"
#include "Modules/ModuleManager.h"
#include "ToolMenus.h"

/** Installs authoring tools for projects using AMaxNavWorldSettings. */
class FMaxNavigationEditorModule final : public IModuleInterface
{
public:
	virtual void StartupModule() override
	{
		UMaxNavEditorTools::Startup();
		if (!IsRunningCommandlet())
		{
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
		UToolMenus::UnRegisterStartupCallback(this);
		UToolMenus::UnregisterOwner(this);
		UMaxNavEditorTools::Shutdown();
	}
};

IMPLEMENT_MODULE(FMaxNavigationEditorModule, MaxNavigationEditor)
