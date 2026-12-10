// Hierarchical model tree dock widget implementation.
// Displays subsystem/page hierarchy nodes and emits navigation requests.
// See docs/guide/14_canvas_widgets_and_app.md

#include "model_browser_widget.h"

#include <QApplication>
#include <QIcon>
#include <QLabel>
#include <QPixmap>
#include <QTreeWidgetItem>
#include <QVBoxLayout>
#include <unordered_map>

#include "canvas/core/block_registry.h"
#include "canvas/render/block_symbol_painter.h"

ModelBrowserWidget::ModelBrowserWidget(QWidget* parent) : QWidget(parent) {
  setObjectName(QStringLiteral("ModelBrowserWidget"));
  auto* layout = new QVBoxLayout(this);
  layout->setContentsMargins(4, 4, 4, 4);
  layout->setSpacing(4);

  auto* title = new QLabel(QStringLiteral("Model Hierarchy"), this);
  title->setStyleSheet(
      "QLabel { font-weight: 600; font-size: 11px; color: #334155; "
      "padding: 2px 4px; }");
  layout->addWidget(title);

  tree_ = new QTreeWidget(this);
  tree_->setHeaderHidden(true);
  tree_->setIconSize(QSize(18, 14));
  tree_->setStyleSheet(
      "QTreeWidget { border: 1px solid #cbd5e1; border-radius: 4px; "
      "font-size: 12px; background: #ffffff; color: #1e293b; outline: 0; }"
      "QTreeWidget::item { padding: 3px 4px; }"
      "QTreeWidget::item:hover { background: #f1f5f9; }"
      "QTreeWidget::item:selected { background: #e0f2fe; color: #0369a1; }"
      "QTreeWidget::item:selected:!active { background: #e0f2fe; color: #0369a1; }"
      "QTreeWidget::branch:hover { background: #f1f5f9; }"
      "QTreeWidget::branch:selected { background: #e0f2fe; }"
      "QTreeWidget::branch:selected:!active { background: #e0f2fe; }");
  layout->addWidget(tree_, 1);

  connect(tree_, &QTreeWidget::itemClicked, this,
          [this](QTreeWidgetItem* item, int) {
            if (!item) return;
            const localroute::Id block_id = static_cast<localroute::Id>(
                item->data(0, Qt::UserRole).toULongLong());
            const localroute::Id parent_page_id = static_cast<localroute::Id>(
                item->data(0, Qt::UserRole + 1).toULongLong());
            emit NavigateRequested(block_id, parent_page_id,
                                   QApplication::keyboardModifiers());
          });
  const auto& reg = canvas::core::BlockRegistry::Default();
  if (const auto* mdl =
          reg.FindByTypeId(std::string("builtin.ports.model_reference"))) {
    root_icon_ = QIcon(QPixmap::fromImage(
        canvas::render::RenderBlockDescriptorIconImage(*mdl, 18, 14, 2.0)));
  }
  if (const auto* sub =
          reg.FindByTypeId(std::string("builtin.ports.subsystem"))) {
    sub_icon_ = QIcon(QPixmap::fromImage(
        canvas::render::RenderBlockDescriptorIconImage(*sub, 18, 14, 2.0)));
  }
}

void ModelBrowserWidget::SetHierarchy(
    const std::vector<HierarchyTreeNode>& nodes, localroute::Id active_page_id) {
  if (nodes == last_nodes_ && active_page_id == last_active_page_id_ &&
      tree_->topLevelItemCount() > 0) {
    return;
  }
  last_nodes_ = nodes;
  last_active_page_id_ = active_page_id;
  tree_->clear();

  std::unordered_map<localroute::Id, QTreeWidgetItem*> by_page;
  QTreeWidgetItem* active_item = nullptr;

  for (const HierarchyTreeNode& n : nodes) {
    QTreeWidgetItem* item = nullptr;
    if (n.is_root || by_page.count(n.parent_page_id) == 0) {
      item = new QTreeWidgetItem(tree_);
    } else {
      item = new QTreeWidgetItem(by_page[n.parent_page_id]);
    }
    item->setText(0, n.name);
    if (n.is_root && !root_icon_.isNull()) {
      item->setIcon(0, root_icon_);
    } else if (!sub_icon_.isNull()) {
      item->setIcon(0, sub_icon_);
    }
    item->setData(0, Qt::UserRole, static_cast<qulonglong>(n.block_id));
    item->setData(0, Qt::UserRole + 1,
                  static_cast<qulonglong>(n.parent_page_id));
    if (n.page_id != 0 || n.is_root) {
      by_page[n.page_id] = item;
    }
    if (n.page_id == active_page_id) {
      active_item = item;
    }
  }
  tree_->expandAll();
  if (active_item) {
    tree_->setCurrentItem(active_item);
  }
}
