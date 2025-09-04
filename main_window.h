#pragma once

#include <QMainWindow>
#include <QStringList>
#include <QMap>
#include "map_canvas.h"
#include <QListWidgetItem>

class QDockWidget;
class QMenu;
class QToolBar;
class QStatusBar;
class QAction;
class QListWidget;
class Ros2BagLoaderPlugin;

namespace mapviz {
    class LayerManager;

class MapvizMainWindow : public QMainWindow
{
    Q_OBJECT

public:
    explicit MapvizMainWindow(QWidget* parent = nullptr);
    ~MapvizMainWindow() override;

protected slots:
    void onFileOpen();
    void onFileExit();
    void onViewFullscreen();
    void onViewLegend(bool checked);
    void onHelpAbout();
    void onLayerListItemChanged(QListWidgetItem* item);
    void updateLayerList();

private:
    void setupUi();
    void setupMenu();
    void setupToolbar();
    void createDockWindows();
    
    MapCanvas* map_canvas_;
    QListWidget* layer_list_;
    QDockWidget* legend_dock_;
    QMenu* file_menu_;
    QMenu* view_menu_;
    QMenu* help_menu_;
    QToolBar* main_toolbar_;
    QStatusBar* status_bar_;
    
    QAction* open_action_;
    QAction* exit_action_;
    QAction* fullscreen_action_;
    QAction* legend_action_;
    QAction* about_action_;
    
    Ros2BagLoaderPlugin* data_loader_;
    LayerManager* layer_manager_;
};

}  // namespace mapviz