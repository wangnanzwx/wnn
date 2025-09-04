// main_window.cpp
#include "main_window.h"
#include <QApplication>
#include <QMenuBar>
#include <QToolBar>
#include <QStatusBar>
#include <QFileDialog>
#include <QDockWidget>
#include <QListWidget>
#include <QPushButton>
#include <QVBoxLayout>
#include <QLabel>
#include <QMessageBox>
#include "map_canvas.h"
#include "ros2bag_loader_plugin.h"
#include "layer_manager.h"

namespace mapviz {

MapvizMainWindow::MapvizMainWindow(QWidget* parent)
    : QMainWindow(parent)
    , map_canvas_(new MapCanvas(this))
    , layer_list_(new QListWidget(this))
    , data_loader_(nullptr)
    , layer_manager_(nullptr)
{
    setupUi();
    setupMenu();
    setupToolbar();

    
    // Create data loading plugin and layer manager
    data_loader_ = new Ros2BagLoaderPlugin();
    if (!data_loader_->Initialize()) {
        // Handle initialization failure
        QMessageBox::critical(this, "Error", "Failed to initialize Ros2BagLoaderPlugin");
        return;
    }
    
    layer_manager_ = new LayerManager(map_canvas_, this);
    
    // Set layer manager
    data_loader_->setLayerManager(layer_manager_);
     createDockWindows();
    // Connect layer manager signals
    connect(layer_manager_, &LayerManager::layerListChanged,
            this, &MapvizMainWindow::updateLayerList);
    
    // Connect layer list signals
    connect(layer_list_, &QListWidget::itemChanged,
            this, &MapvizMainWindow::onLayerListItemChanged);
            
    // Connect menu actions to plugin
    connect(open_action_, &QAction::triggered, data_loader_, &Ros2BagLoaderPlugin::onOpenFile);
    connect(open_action_, &QAction::triggered, this, &MapvizMainWindow::onFileOpen);
    // Place in MapvizMainWindow constructor, after data_loader_ is created
    connect(data_loader_, &Ros2BagLoaderPlugin::playbackPaused,
            [this]() { map_canvas_->setFrameRate(0); });

    connect(data_loader_, &Ros2BagLoaderPlugin::playbackResumed,
            [this]() { map_canvas_->setFrameRate(30.0); });
    // Initialize layer list
    updateLayerList();
}

MapvizMainWindow::~MapvizMainWindow() = default;

void MapvizMainWindow::setupUi()
{
    setCentralWidget(map_canvas_);
    setWindowTitle("Mapviz Viewer");
    resize(1400, 900);
    
    // Set status bar
    status_bar_ = statusBar();
    status_bar_->showMessage("Ready");
}

void MapvizMainWindow::setupMenu()
{
    file_menu_ = menuBar()->addMenu("&File");
    open_action_ = new QAction("&Open...", this);
    exit_action_ = new QAction("E&xit", this);
    
    connect(exit_action_, &QAction::triggered, QApplication::instance(), &QApplication::quit);
    
    file_menu_->addAction(open_action_);
    file_menu_->addAction(exit_action_);
    
    view_menu_ = menuBar()->addMenu("&View");
    fullscreen_action_ = new QAction("&Fullscreen", this);
    fullscreen_action_->setCheckable(true);
    
    connect(fullscreen_action_, &QAction::triggered, this, &MapvizMainWindow::onViewFullscreen);
    
    view_menu_->addAction(fullscreen_action_);
    
    help_menu_ = menuBar()->addMenu("&Help");
    about_action_ = new QAction("&About", this);
    connect(about_action_, &QAction::triggered, this, &MapvizMainWindow::onHelpAbout);
    help_menu_->addAction(about_action_);
}

void MapvizMainWindow::setupToolbar()
{
    main_toolbar_ = addToolBar("Main");
    main_toolbar_->addAction(open_action_);
    main_toolbar_->addSeparator();
}

void MapvizMainWindow::createDockWindows()
{
    // Layer list
    legend_dock_ = new QDockWidget("Layers", this);
    legend_dock_->setWidget(layer_list_);
    addDockWidget(Qt::RightDockWidgetArea, legend_dock_);

    // ✅ Playback control panel
    QDockWidget* playbackDock = new QDockWidget("Playback", this);
    playbackDock->setWidget(data_loader_->getConfigWidget());
    addDockWidget(Qt::LeftDockWidgetArea, playbackDock);

    view_menu_->addAction(legend_dock_->toggleViewAction());
    view_menu_->addAction(playbackDock->toggleViewAction());
}
void MapvizMainWindow::onFileOpen()
{
    // This function now only serves as an auxiliary, actual file opening is handled by the plugin
    // Additional logic can be added here if needed
}

void MapvizMainWindow::onFileExit()
{
    QApplication::instance()->quit();
}

void MapvizMainWindow::onViewFullscreen()
{
    if (isFullScreen()) {
        showNormal();
    } else {
        showFullScreen();
    }
}

void MapvizMainWindow::onViewLegend(bool checked)
{
    legend_dock_->setVisible(checked);
}

void MapvizMainWindow::onHelpAbout()
{
    QMessageBox::about(this, "关于", "Mapviz Viewer\n一个用于可视化ROS2数据的工具");
}

void MapvizMainWindow::onLayerListItemChanged(QListWidgetItem* item) {
    if (item && layer_manager_) {
        std::string layer_name = item->text().toStdString();
        bool visible = (item->checkState() == Qt::Checked);
        layer_manager_->showLayer(layer_name, visible);
        map_canvas_->refresh();
    }
}

void MapvizMainWindow::updateLayerList() {
    if (!layer_list_ || !layer_manager_) return;

    layer_list_->clear();

    std::vector<std::string> layer_names = layer_manager_->getLayerNames();
    for (const std::string& name : layer_names) {
        QString qname = QString::fromStdString(name);
        QListWidgetItem* item = new QListWidgetItem(qname);
        item->setFlags(item->flags() | Qt::ItemIsUserCheckable);
        item->setCheckState(layer_manager_->isLayerVisible(name) ? Qt::Checked : Qt::Unchecked);
        layer_list_->addItem(item);
    }
}

} // namespace mapviz
