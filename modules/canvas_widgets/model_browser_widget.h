// HierarchyTreeNode struct and ModelBrowserWidget dock declaration.
// Supports navigating root and nested subsystem pages from the sidebar.
// See docs/guide/14_canvas_widgets_and_app.md

#ifndef LOCALROUTE_CANVAS_WIDGETS_MODEL_BROWSER_WIDGET_H_
#define LOCALROUTE_CANVAS_WIDGETS_MODEL_BROWSER_WIDGET_H_

#include <QIcon>
#include <QString>
#include <QTreeWidget>
#include <QWidget>
#include <limits>
#include <vector>

#include "localroute/local_route_solver.h"

struct HierarchyTreeNode {
  localroute::Id page_id = 0;
  localroute::Id parent_page_id = 0;
  localroute::Id block_id = 0;
  QString name;
  bool is_root = false;

  bool operator==(const HierarchyTreeNode& rhs) const {
    return page_id == rhs.page_id && parent_page_id == rhs.parent_page_id &&
           block_id == rhs.block_id && name == rhs.name &&
           is_root == rhs.is_root;
  }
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
  QIcon root_icon_;
  QIcon sub_icon_;
  std::vector<HierarchyTreeNode> last_nodes_;
  localroute::Id last_active_page_id_ =
      std::numeric_limits<localroute::Id>::max();
};

#endif  // LOCALROUTE_CANVAS_WIDGETS_MODEL_BROWSER_WIDGET_H_
