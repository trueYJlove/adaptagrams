#ifndef LOCALROUTE_QT_DEMO_MODEL_BROWSER_WIDGET_H_
#define LOCALROUTE_QT_DEMO_MODEL_BROWSER_WIDGET_H_

#include <QString>
#include <QTreeWidget>
#include <QWidget>
#include <vector>

#include "localroute/local_route_solver.h"

struct HierarchyTreeNode {
  localroute::Id page_id = 0;
  localroute::Id parent_page_id = 0;
  localroute::Id block_id = 0;
  QString name;
  bool is_root = false;
};

class ModelBrowserWidget final : public QWidget {
  Q_OBJECT

 public:
  explicit ModelBrowserWidget(QWidget* parent = nullptr);

  void SetHierarchy(const std::vector<HierarchyTreeNode>& nodes,
                    localroute::Id active_page_id);
  QTreeWidget* tree_widget() const { return tree_; }

 signals:
  void NavigateRequested(localroute::Id block_id, localroute::Id parent_page_id,
                         Qt::KeyboardModifiers modifiers);

 private:
  QTreeWidget* tree_ = nullptr;
};

#endif  // LOCALROUTE_QT_DEMO_MODEL_BROWSER_WIDGET_H_
