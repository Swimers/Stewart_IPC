#include "MainWindow.h"
#include "ui_MainWindow.h"

#include <QDockWidget>
#include <QFrame>
#include <QMenu>
#include <QMenuBar>
#include <QScrollArea>
#include <QToolBar>

void MainWindow::setupWorkspace()
{
    setDockOptions(QMainWindow::AllowNestedDocks | QMainWindow::AllowTabbedDocks);
    setTabPosition(Qt::AllDockWidgetAreas, QTabWidget::North);

    auto* connectionBar = new QToolBar(QString::fromUtf8("连接"), this);
    connectionBar->setObjectName(QStringLiteral("connectionToolbar"));
    connectionBar->setMovable(false);
    connectionBar->setFloatable(false);
    connectionBar->toggleViewAction()->setEnabled(false);
    addToolBar(Qt::TopToolBarArea, connectionBar);
    connectionBar->addWidget(ui->connectionGroup);

    auto* viewMenu = menuBar()->addMenu(QString::fromUtf8("视图"));
    viewMenu->setObjectName(QStringLiteral("workspaceViewMenu"));
    QList<QDockWidget*> docks;
    QList<QDockWidget*> defaultVisible;
    QDockWidget* scene = nullptr;
    QDockWidget* charts = nullptr;
    auto* tabs = ui->tabWidget;
    while (tabs->count() > 0) {
        auto* page = tabs->widget(0);
        auto* dock = new QDockWidget(tabs->tabText(0), this);
        dock->setObjectName(page->objectName() + QStringLiteral("Dock"));
        tabs->removeTab(0);

        if (page == ui->viz3dTab) {
            // Keep the native Qt 3D window out of a scroll viewport.
            dock->setWidget(page);
            scene = dock;
        } else {
            auto* scroll = new QScrollArea(dock);
            scroll->setFrameShape(QFrame::NoFrame);
            scroll->setWidgetResizable(true);
            scroll->setWidget(page);
            dock->setWidget(scroll);
        }
        if (page == ui->chartsTab) {
            charts = dock;
        }
        if (page == ui->viz3dTab || page == ui->chartsTab
            || page == ui->followTab || page == ui->acquisitionTab) {
            defaultVisible.append(dock);
        }

        docks.append(dock);
        viewMenu->addAction(dock->toggleViewAction());
    }
    // All page widgets and the connection group now have new owners.
    ui->centralWidget->hide();

    const auto resetLayout = [this, docks, scene, charts, defaultVisible]() {
        for (auto* dock : docks) {
            dock->hide();
            if (dock->isFloating()) {
                dock->setFloating(false);
            }
            removeDockWidget(dock);
        }

        addDockWidget(Qt::LeftDockWidgetArea, scene);
        splitDockWidget(scene, charts, Qt::Horizontal);
        for (auto* dock : docks) {
            if (dock != scene && dock != charts) {
                addDockWidget(Qt::LeftDockWidgetArea, dock);
                tabifyDockWidget(charts, dock);
            }
        }
        for (auto* dock : docks) {
            dock->setVisible(defaultVisible.contains(dock));
        }
        charts->raise();
        const int workspaceWidth = contentsRect().width();
        resizeDocks({scene, charts}, {workspaceWidth * 55 / 100, workspaceWidth * 45 / 100},
                    Qt::Horizontal);
    };
    viewMenu->addSeparator();
    auto* resetAction = viewMenu->addAction(QString::fromUtf8("恢复并排布局"));
    resetAction->setObjectName(QStringLiteral("resetWorkspaceLayout"));
    connect(resetAction, &QAction::triggered, this, resetLayout);
    resetLayout();
}
