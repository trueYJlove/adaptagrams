// Implements recursive-descent arithmetic parser for DefaultSymbolEvaluator.
// Layer: L1 canvas_core (Qt5::Core only; zero QtGui/QtWidgets dependencies).
// See docs/guide/11_canvas_core.md

#include "canvas/core/symbol_evaluator.h"

#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <sstream>
#include <string>

namespace canvas::core {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kEuler = 2.71828182845904523536;

class ExprParser {
 public:
  ExprParser(const std::string& input,
             const std::unordered_map<std::string, double>& vars)
      : src_(input), vars_(vars) {}

  EvalResult Parse() {
    EvalResult res;
    pos_ = 0;
    depth_ = 0;
    error_.clear();
    SkipWs();
    if (pos_ >= src_.size()) {
      res.error = "empty";
      return res;
    }
    const double val = ParseExpr();
    if (!error_.empty()) {
      res.error = error_;
      return res;
    }
    SkipWs();
    if (pos_ < src_.size()) {
      res.error = "syntax";
      return res;
    }
    if (!std::isfinite(val)) {
      res.error = "non-finite";
      return res;
    }
    res.ok = true;
    res.numeric_value = (val == 0.0) ? 0.0 : val;
    res.display_text = DefaultSymbolEvaluator::FormatNumber(res.numeric_value);
    return res;
  }

 private:
  void SkipWs() {
    while (pos_ < src_.size() &&
           std::isspace(static_cast<unsigned char>(src_[pos_]))) {
      ++pos_;
    }
  }

  struct DepthGuard {
    explicit DepthGuard(ExprParser* p) : parser(p) {
      ++parser->depth_;
      if (parser->depth_ > kMaxRecursionDepth && parser->error_.empty()) {
        parser->error_ = "max recursion depth exceeded";
      }
    }
    ~DepthGuard() { --parser->depth_; }
    bool ok() const { return parser->error_.empty(); }
    ExprParser* parser;
  };

  double ParseExpr() {
    DepthGuard guard(this);
    if (!guard.ok()) return 0.0;
    double lhs = ParseTerm();
    while (error_.empty()) {
      SkipWs();
      if (pos_ < src_.size() && (src_[pos_] == '+' || src_[pos_] == '-')) {
        const char op = src_[pos_++];
        const double rhs = ParseTerm();
        if (!error_.empty()) return 0.0;
        lhs = (op == '+') ? (lhs + rhs) : (lhs - rhs);
      } else {
        break;
      }
    }
    return lhs;
  }

  double ParseTerm() {
    double lhs = ParsePower();
    while (error_.empty()) {
      SkipWs();
      if (pos_ < src_.size() && (src_[pos_] == '*' || src_[pos_] == '/')) {
        const char op = src_[pos_++];
        const double rhs = ParsePower();
        if (!error_.empty()) return 0.0;
        if (op == '*') {
          lhs *= rhs;
        } else {
          if (std::abs(rhs) <= 1e-18) {
            error_ = "div by zero";
            return 0.0;
          }
          lhs /= rhs;
        }
      } else {
        break;
      }
    }
    return lhs;
  }

  double ParsePower() {
    DepthGuard guard(this);
    if (!guard.ok()) return 0.0;
    const double base = ParseUnary();
    if (!error_.empty()) return 0.0;
    SkipWs();
    if (pos_ < src_.size() && src_[pos_] == '^') {
      ++pos_;
      const double exp = ParsePower();
      if (!error_.empty()) return 0.0;
      return std::pow(base, exp);
    }
    return base;
  }

  double ParseUnary() {
    DepthGuard guard(this);
    if (!guard.ok()) return 0.0;
    SkipWs();
    if (pos_ < src_.size() && (src_[pos_] == '+' || src_[pos_] == '-')) {
      const char op = src_[pos_++];
      const double v = ParseUnary();
      return (op == '-') ? -v : v;
    }
    return ParsePrimary();
  }

  double ParsePrimary() {
    SkipWs();
    if (pos_ >= src_.size()) {
      error_ = "expected operand";
      return 0.0;
    }
    const char ch = src_[pos_];
    if (ch == '(') {
      ++pos_;
      const double inner = ParseExpr();
      if (!error_.empty()) return 0.0;
      SkipWs();
      if (pos_ >= src_.size() || src_[pos_] != ')') {
        error_ = "missing ')'";
        return 0.0;
      }
      ++pos_;
      return inner;
    }
    if (std::isdigit(static_cast<unsigned char>(ch)) || ch == '.') {
      const char* start = src_.c_str() + pos_;
      char* end = nullptr;
      const double val = std::strtod(start, &end);
      if (end == start) {
        error_ = "bad number";
        return 0.0;
      }
      pos_ = static_cast<std::size_t>(end - src_.c_str());
      return val;
    }
    if (std::isalpha(static_cast<unsigned char>(ch)) || ch == '_') {
      const std::size_t begin = pos_;
      while (pos_ < src_.size() &&
             (std::isalnum(static_cast<unsigned char>(src_[pos_])) ||
              src_[pos_] == '_')) {
        ++pos_;
      }
      const std::string ident = src_.substr(begin, pos_ - begin);
      SkipWs();
      if (pos_ < src_.size() && src_[pos_] == '(') {
        error_ = "unsupported call";
        return 0.0;
      }
      if (ident == "pi" || ident == "PI") return kPi;
      if (ident == "e") return kEuler;
      const auto it = vars_.find(ident);
      if (it == vars_.end()) {
        error_ = std::string("undef: ") + ident;
        return 0.0;
      }
      return it->second;
    }
    error_ = "unexpected token";
    return 0.0;
  }

  static constexpr int kMaxRecursionDepth = 128;

  const std::string& src_;
  const std::unordered_map<std::string, double>& vars_;
  std::size_t pos_ = 0;
  int depth_ = 0;
  std::string error_;
};

}  // namespace

void DefaultSymbolEvaluator::SetVariable(const std::string& name,
                                         double value) {
  if (!name.empty()) {
    variables_[name] = value;
  }
}

bool DefaultSymbolEvaluator::RemoveVariable(const std::string& name) {
  return variables_.erase(name) > 0;
}

void DefaultSymbolEvaluator::ClearVariables() { variables_.clear(); }

bool DefaultSymbolEvaluator::TryGetVariable(const std::string& name,
                                            double* out_value) const {
  const auto it = variables_.find(name);
  if (it == variables_.end()) {
    return false;
  }
  if (out_value) {
    *out_value = it->second;
  }
  return true;
}

EvalResult DefaultSymbolEvaluator::Evaluate(const std::string& expr) const {
  ExprParser parser(expr, variables_);
  return parser.Parse();
}

std::string DefaultSymbolEvaluator::FormatNumber(double value) {
  if (!std::isfinite(value)) {
    return "NaN";
  }
  if (std::abs(value) < 1e-12) {
    return "0";
  }
  std::ostringstream oss;
  oss.precision(6);
  oss << std::defaultfloat << value;
  return oss.str();
}

}  // namespace canvas::core
