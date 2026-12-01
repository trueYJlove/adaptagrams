#include "model_browser_widget.h"

#include <QApplication>
#include <QLabel>
#include <QTreeWidgetItem>
#include <QVBoxLayout>
#include <unordered_map>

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
  tree_->setStyleSheet(
      "QTreeWidget { border: 1px solid #cbd5e1; border-radius: 4px; "
      "font-size: 12px; background: #ffffff; }"
      "QTreeWidget::item { padding: 3px 4px; }"
      "QTreeWidget::item:selected { background: #e0f2fe; color: #0369a1; }");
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
}

void ModelBrowserWidget::SetHierarchy(
    const std::vector<HierarchyTreeNode>& nodes, localroute::Id active_page_id) {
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
