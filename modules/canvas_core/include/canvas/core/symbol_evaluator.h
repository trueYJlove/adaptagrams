// Declares ISymbolEvaluator and DefaultSymbolEvaluator for numeric expressions.
// Layer: L1 canvas_core (Qt5::Core only; zero QtGui/QtWidgets dependencies).
// See docs/guide/11_canvas_core.md

#ifndef LOCALROUTE_MODULES_CANVAS_CORE_SYMBOL_EVALUATOR_H_
#define LOCALROUTE_MODULES_CANVAS_CORE_SYMBOL_EVALUATOR_H_

#include <string>
#include <unordered_map>

namespace canvas::core {

struct EvalResult {
  bool ok = false;
  double numeric_value = 0.0;
  std::string display_text;
  std::string error;
};

class ISymbolEvaluator {
 public:
  virtual ~ISymbolEvaluator() = default;
  virtual EvalResult Evaluate(const std::string& expr) const = 0;
};

// Pure C++17 recursive-descent arithmetic and workspace symbol evaluator.
class DefaultSymbolEvaluator final : public ISymbolEvaluator {
 public:
  DefaultSymbolEvaluator() = default;

  void SetVariable(const std::string& name, double value);
  bool RemoveVariable(const std::string& name);
  void ClearVariables();
  bool TryGetVariable(const std::string& name, double* out_value) const;

  EvalResult Evaluate(const std::string& expr) const override;

  static std::string FormatNumber(double value);

 private:
  std::unordered_map<std::string, double> variables_;
};

}  // namespace canvas::core

#endif  // LOCALROUTE_MODULES_CANVAS_CORE_SYMBOL_EVALUATOR_H_
