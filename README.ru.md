# MaxNavigation

[English](README.md) · Unreal Engine 5.9 · Win64

Поместите репозиторий в Plugins/MaxNavigation. Включите MaxNavigation в проекте. Добавьте MaxNavigation в зависимости модуля игры для C++. Соберите Editor и перезапустите редактор.

## Выбор пути

Для графа унаследуйте настройки мира от AMaxNavWorldSettings и назначьте класс до создания карты. Карты с одной сеткой Recast могут оставить свой класс. Создайте наследника UMaxNavPointBase с полем комнаты или команды и переопределите RefreshRegion. Выберите PointClass в Project Settings → Plugins → Navigation. Режим Max Navigation позволяет выбрать другой совместимый класс отдельной точки. Для именованных целей служит WaypointClass.

Расставьте точки на высоте пола, проверьте красные маркеры, посмотрите предварительный расчёт и примените его. Пересчёт заменяет и ручные связи. Настройки Mode и Priority наследуются от проекта через World Settings до AMaxNavigationVolume. Приоритет объёма важнее вложенности. Избегайте пересечений без вложенности при равном приоритете. Recast и Hybrid требуют NavMeshBoundsVolume и проходимую геометрию. В Hybrid после неполного пути запускается второй поиск. Создайте переходы через FMaxNavRoutePlanner::BuildTransitions и поправьте направления в World Settings.

Вызывайте Preview Route и Request Route из UMaxNavLibrary. Передавайте позиции ног в сантиметрах мира. Request Route принимает полный путь и возвращает ID перемещения UE или ноль при отказе. Штатный MoveTo работает с зарегистрированным провайдером UE. Для отменяемого запроса между точками служит UMaxNavAsync. У Nav Link Proxy включите Smart Link Is Relevant. Уберите дублирующую простую связь, если при отключении умной проход должен закрываться. Завершение перехода реализует игра.

Для запрета используйте Dynamic Obstacle или NavModifierComponent с NavArea_Null. Для обновления сетки в игре включите Dynamic или Dynamic Modifiers Only. Установите UMaxNavFollowingComponent на контроллер. Для одного движения доступен один способ обхода. Выберите RVO, Detour Crowd для коридора сетки, Custom с реализацией UMaxNavAvoidanceStrategy::Steer или None.

## Проверка

Запустите Max.Navigation.World и Max.Navigation.Hybrid в Automation с указанными настройками мира. Max.Navigation.ModeDrag требует открытого окна редактора и -MaxNavEditFixture на тестовой карте. Клавиша P включает слой Navigation. Используйте max.Nav.ErrorsOnly 1 и max.Nav.Floor в сантиметрах.

## Диагностика и API

Выберите MaxNavigation в Gameplay Debugger. Для записи Visual Logger используйте -EnableAILogging. Для Insights укажите -trace=default,MaxNavigation,MaxAI -tracefile=run.utrace. Сопоставляйте события по миру, агенту и номеру команды. Для отдельной сборки Insights поместите плагин и его зависимости в движок с исходным кодом и включите модуль MaxNavigationInsights для цели UnrealInsights. Отдельному просмотрщику нужен совместимый модуль для отображения своей дорожки.

Из каталога плагина выполните `doxygen Docs/Doxyfile` или `python Docs/render.py` для локального HTML-справочника без зависимостей. Откройте Docs/html/index.html.
