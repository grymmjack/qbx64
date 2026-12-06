// QBX64 Compiler
// Copyright (c) 2026, QB64 Phoenix Edition Team

#pragma once

// Semantic analyser — walks the AST, resolves symbols, type-checks, and
// annotates expression nodes with their resolved TypeRef.
//
// Design notes:
//  - A single pass over the AST. Does not mutate the tree structurally
//    (it only sets Expr::type on expression nodes and may inject CastExpr
//    wrappers for implicit conversions).
//  - Populates a SymbolTable with all declared symbols.
//  - All errors are routed through the DiagnosticSink; the analyzer continues
//    after non-fatal errors to collect as many diagnostics as possible.
//  - The DefaultTypeTable is updated in-place when DEFINT / DEFSNG / etc.
//    statements are encountered.

#include "../runtime/qbx_clock.hpp"
#include "../runtime/qbx_graphics.hpp"
#include "../runtime/qbx_math.hpp"
#include "../runtime/qbx_string.hpp"

#include "qbx_const.hpp"

#include "ast.hpp"
#include "builtin_constants.hpp"
#include "builtins.hpp"
#include "diagnostics.hpp"
#include "keywords.hpp"
#include "symbol_table.hpp"
#include "type_system.hpp"
#include <algorithm>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <unordered_set>
#include <vector>

namespace QBC {

    // Count significant decimal digits in a float literal token, ignoring sign,
    // decimal point, exponent, and type suffix.
    inline int32_t CountSignificantDigits(std::string_view raw) {
        bool started = false;
        int32_t count = 0;
        bool inExponent = false;
        bool inSuffix = false;
        for (char ch : raw) {
            if (inSuffix) {
                break;
            }
            const char up = static_cast<char>(QBX::String::ToUpper(ch));
            if (up == 'E' || up == 'D' || up == 'F') {
                inExponent = true;
                continue;
            }
            if (inExponent) {
                if (up == '+' || up == '-') {
                    continue;
                }
                if (QBX::String::IsDecimalDigit(ch)) {
                    continue;
                }
                inExponent = false;
                inSuffix = true;
                continue;
            }
            if (ch == '.' || ch == '+' || ch == '-') {
                continue;
            }
            if (QBX::String::IsDecimalDigit(ch)) {
                if (ch != '0' || started) {
                    started = true;
                    ++count;
                }
            } else {
                inSuffix = true;
            }
        }
        return count;
    }

    struct SemanticAnalyzerOptions {
        bool defaultArraysDynamic = false;
        bool requireExplicitVariables = false;
        bool requireExplicitArrays = false;
        // Per-location array mode changes produced by the preprocessor from $DYNAMIC/$STATIC.
        std::vector<std::pair<SourceLocation, bool>> arrayModeChanges;
        // Per-location $ALIGN changes produced by the preprocessor from $ALIGN:ON/OFF.
        std::vector<std::pair<SourceLocation, bool>> alignChanges;
        bool isMainModule = true;
        bool showWarnings = false;
    };

    class SemanticAnalyzer {
        Symbol *LookupArray(std::string_view name);
        const Symbol *LookupArray(std::string_view name) const;

      public:
        // The analyser takes ownership of nothing; all objects are external.
        SemanticAnalyzer(DiagnosticSink &sink, SymbolTable &symbols, TypeSystem &types, const SemanticAnalyzerOptions &opts = {});

        // Run the analysis pass over a parsed translation unit.
        // Returns true if no errors were emitted.
        bool Analyze(TranslationUnit &tu);

      private:
        DiagnosticSink &sink;
        SymbolTable &symbols;
        TypeSystem &types;
        DefaultTypeTable defaults;
        int32_t optionBase = 0;
        bool defaultArraysDynamic = false;
        bool requireExplicitVariables = false;
        bool requireExplicitArrays = false;
        bool isMainModule = true;
        bool showWarnings = false;
        std::vector<std::pair<SourceLocation, bool>> arrayModeChanges;
        std::vector<std::pair<SourceLocation, bool>> alignChanges;

        // Current SUB/FUNCTION return type (nullptr at module level)
        std::shared_ptr<TypeRef> returnType;
        bool inSub = false;
        bool inFunction = false;
        bool inDefFn = false;
        std::string currentFunctionName;

        // Routine / control-block nesting tracking for module-level-only definitions.
        int32_t routineDepth = 0;      // inside a SUB/FUNCTION/DEF FN body
        int32_t controlBlockDepth = 0; // inside IF/SELECT/FOR/WHILE/DO (not routine body)
        std::string currentRoutineKey; // empty at module level; "SUB_s" / "FUNC_LONG_f" inside routines

        // Open-array parameter tracking.  When an array parameter is declared without
        // explicit commas (a() as opposed to a(,)) we collect the dimension counts from
        // actual arguments and from indexing inside the routine, then resolve a single
        // consistent count after the whole unit has been analysed.
        struct OpenArrayParamKey {
            std::string routine; // canonical upper-case routine name
            std::string param;   // canonical upper-case parameter name

            bool operator==(const OpenArrayParamKey &other) const noexcept {
                return routine == other.routine && param == other.param;
            }
        };

        struct OpenArrayParamKeyHash {
            std::size_t operator()(const OpenArrayParamKey &k) const noexcept {
                // Combine hashes using boost::hash_combine-like algorithm.
                std::size_t h1 = std::hash<std::string>{}(k.routine);
                std::size_t h2 = std::hash<std::string>{}(k.param);
                return h1 ^ (h2 + 0x9e3779b97f4a7c15ULL + (h1 << 6) + (h1 >> 2));
            }
        };

        struct OpenArrayParamObservation {
            int32_t concreteCount = -1; // -1 when the observation is a dependency on another parameter
            OpenArrayParamKey dependency;
            bool hasDependency = false;
            SourceLocation loc;
        };

        std::unordered_map<OpenArrayParamKey, std::vector<OpenArrayParamObservation>, OpenArrayParamKeyHash> openArrayParamObservations;
        std::unordered_map<std::string, ParamSpec *> activeRoutineArrayParams;
        std::unordered_map<OpenArrayParamKey, ParamDecl *, OpenArrayParamKeyHash> openArrayParamDeclMap;
        std::string currentRoutineName;

        // First pass: hoist all top-level SUB/FUNCTION/TYPE declarations so they
        // can be called before their definition is encountered.
        void HoistDeclarations(TranslationUnit &tu);

        // After the main analysis pass, resolve any open array parameter dimension
        // counts and emit errors for inconsistent usage.
        void ResolveOpenArrayParameters();

        bool ArraysDynamicAt(const SourceLocation &loc) const;
        bool AlignAt(const SourceLocation &loc) const;

        // ── Statement visitors ────────────────────────────────────────────────────
        void AnalyzeLock(LockStmt &stmt);
        void AnalyzeKey(KeyStmt &stmt);
        void AnalyzeOnEvent(OnEventStmt &stmt);
        void AnalyzeStmt(Stmt &stmt);
        void AnalyzeBlock(BlockStmt &block);
        void AnalyzeDim(DimStmt &dim);

        void GenerateArrayInitAssignments(ExprPtr expr, const std::string &arrayName, const TypeRef &arrayType, std::vector<int64_t> currentIndices,
                                          std::vector<StmtPtr> &assignments, SourceLocation loc);

        void AnalyzeOptionBase(OptionBaseStmt &opt);
        void AnalyzeConst(ConstStmt &cst);
        void AnalyzeDefType(DefTypeStmt &def);
        void AnalyzeDefine(DefineStmt &def);
        void AnalyzeIf(IfStmt &ifStmt);
        void AnalyzeSelect(SelectStmt &sel);
        void AnalyzeFor(ForStmt &forStmt);
        void AnalyzeDoLoop(DoLoopStmt &doLoop);
        void AnalyzeWhile(WhileStmt &whl);
        void AnalyzeSubDef(SubDefStmt &sub);
        void AnalyzeFunctionDef(FunctionDefStmt &fn);
        void AnalyzeDeclare(DeclareStmt &decl);
        void AnalyzeTypeDef(TypeDefStmt &td);
        void AnalyzeEnumDef(EnumDefStmt &stmt);
        void AnalyzePrint(PrintStmt &print);
        void AnalyzeDraw(DrawStmt &draw);
        void AnalyzeOut(OutStmt &out);
        void AnalyzeRun(RunStmt &run);
        void AnalyzeChain(ChainStmt &chain);
        void AnalyzeInput(InputStmt &input);
        void AnalyzeErase(EraseStmt &eraseStmt);
        void AnalyzeLabel(LabelStmt &label);
        void AnalyzeGoto(GotoStmt &gt);
        void AnalyzeGosub(GosubStmt &gs);
        void AnalyzeReturn(ReturnStmt &ret);
        void AnalyzeOnGoto(OnGotoStmt &onGoto);
        void AnalyzeOnError(OnErrorStmt &onError);
        void AnalyzeAssert(AssertStmt &assertStmt);
        void AnalyzeTimer(TimerStmt &timer);
        void AnalyzeSignal(SignalStmt &stmt);
        void AnalyzeRaiseSignal(RaiseSignalStmt &stmt);
        void AnalyzeUEvent(UEventStmt &stmt);
        void AnalyzeSetUEvent(SetUEventStmt &stmt);
        void AnalyzeOpen(OpenStmt &open);
        void AnalyzeClose(CloseStmt &close);
        void AnalyzeAssign(AssignStmt &assign);
        void AnalyzeCallStmt(CallStmt &call);
        void AnalyzeGetPut(GetPutStmt &gp);
        void AnalyzeGraphicsLine(LineStmt &line);
        void AnalyzeCircle(CircleStmt &circle);
        void AnalyzePaint(PaintStmt &paint);
        void AnalyzePalette(PaletteStmt &palette);
        void AnalyzePset(PsetStmt &pset);
        void AnalyzeWindow(WindowStmt &window);
        void AnalyzeView(ViewStmt &view);
        void AnalyzeViewPrint(ViewPrintStmt &viewPrint);
        void AnalyzeMapTriangle(MapTriangleStmt &mt);
        void AnalyzeDepthBuffer(DepthBufferStmt &db);
        void AnalyzePutImage(PutImageStmt &pi);
        void AnalyzeData(DataStmt &data);
        void AnalyzeField(FieldStmt &stmt);
        void AnalyzeLSet(LSetStmt &stmt);
        void AnalyzeMidStmt(MidStmt &stmt);
        void AnalyzeAscStmt(AscStmt &stmt);
        void AnalyzeRead(ReadStmt &read);
        void AnalyzeCommon(CommonStmt &common);
        void AnalyzeSwap(SwapStmt &sw);
        void AnalyzeShared(SharedStmt &shared);

        // Post-analysis pass: emit errors for non-external procedures that still have
        // unrefined AS ANY parameters (i.e., parameters that were never called with a
        // concrete UDT argument and no concrete definition was seen in this TU).
        void ValidateProcedureDeclarations();

        // ── Expression visitors ───────────────────────────────────────────────────
        void AnalyzeExpr(Expr &expr);
        void AnalyzeIntLiteral(IntLiteralExpr &lit);
        void AnalyzeFloatLiteral(FloatLiteralExpr &lit);
        void AnalyzeStringLiteral(StringLiteralExpr &lit);
        void AnalyzeVariable(VariableExpr &var);
        void AnalyzeUnary(UnaryExpr &unary);
        void AnalyzeBinary(BinaryExpr &bin);
        void AnalyzeCall(CallExpr &call);
        void AnalyzeIndex(IndexExpr &idx);
        void AnalyzeMember(MemberExpr &mem);
        bool TryResolveLenTypeToken(std::string_view token, TypeRef &out) const;
        bool TryResolveLenMemberType(const Expr &expr, TypeRef &out);

        struct ConstValue {
            bool isString = false;
            bool isFloat = false;
            bool isUnsigned = false; // Track if this is an unsigned value
            std::string stringValue;
            long double floatValue = 0.0L;
            int64_t intValue = 0;
            uint64_t uintValue = 0;
        };

        bool EvalConstExpr(const Expr &expr, ConstValue &out, std::vector<std::string> &stack);
        bool EvalConstExpr(const Expr &expr, ConstValue &out);
        bool ResolveFixedLength(const TypeRef &typeRef, const SourceLocation &loc, int64_t &outLength);
        [[nodiscard]] bool IsPrimitiveConstType(const TypeRef &type) const;
        [[nodiscard]] bool IsUnsignedType(const TypeRef &type) const;
        void StoreConstSymbolValue(Symbol &symbol, const ConstValue &value);
        ConstValue CastConstValue(const ConstValue &value, const TypeRef &target);

        // ── Helpers ───────────────────────────────────────────────────────────────

        // Coerce expr to targetType, wrapping in CastExpr if needed.
        ExprPtr Coerce(ExprPtr expr, std::shared_ptr<TypeRef> targetType, const SourceLocation &loc);

        // Return a short human-readable name for an expression (e.g. variable or
        // array element name), or an empty string if none can be determined.
        [[nodiscard]] std::string GetBaseIdentifier(const Expr &expr) const;
        [[nodiscard]] std::string ExpressionName(const Expr &expr) const;

        // Resolve the type of an identifier, applying DEF* defaults if needed.
        [[nodiscard]] std::shared_ptr<TypeRef> ResolveDefaultType(std::string_view name) const;

        // Math builtins are overloaded based on their argument type (like std::cos).
        // Returns the result type for a math builtin call, or nullptr if `name` is not
        // a math function. The arguments must already have been analyzed.
        [[nodiscard]] std::shared_ptr<TypeRef> ResolveMathReturnType(BuiltinId builtinId, const std::vector<ExprPtr> &args) const;

        // Compute the common arithmetic type of a list of expressions, following the
        // usual arithmetic conversion/promotion rules used by _MIN, _MAX, and _CLAMP.
        [[nodiscard]] std::shared_ptr<TypeRef> CommonMathType(const std::vector<ExprPtr> &args) const;

        // Returns true if `name` starts with a single leading underscore (but not two or more).
        [[nodiscard]] static bool IsSingleLeadingUnderscore(std::string_view name);

        // Returns true if `name` is a reserved QBX64/QB64-PE internal identifier
        // (keyword, built-in function, or constant). Used when allowing single-underscore
        // references and rejecting user declarations that use them.
        [[nodiscard]] bool IsReservedInternalName(std::string_view name) const;

        // Returns true if `name` (without a type suffix) is the base name of a
        // string-returning built-in function or system variable. Used to enforce
        // that string builtins are referenced with a trailing '$'.
        [[nodiscard]] bool IsStringBuiltinBase(std::string_view name) const;

        // Helpers for enforcing module-level definitions and routine-local TYPEs.
        [[nodiscard]] bool IsAtModuleLevel() const {
            return routineDepth == 0 && controlBlockDepth == 0;
        }

        [[nodiscard]] bool IsInsideControlBlock() const {
            return controlBlockDepth > 0;
        }

        [[nodiscard]] bool IsInsideRoutine() const {
            return routineDepth > 0;
        }

        [[nodiscard]] std::string ResolveUserType(std::string_view name) const;
        void ResolveTypeRef(TypeRef &ref) const;
        [[nodiscard]] static std::string MangleLocalTypeName(std::string_view routineKey, std::string_view typeName);
        [[nodiscard]] static std::string SubRoutineKey(std::string_view name);
        [[nodiscard]] static std::string FunctionRoutineKey(std::string_view name, const TypeRef &returnType);

        // Validate that a user-defined identifier does not start with a single leading underscore
        // and is not a reserved keyword or built-in function name.
        bool ValidateUserIdentifier(std::string_view name, const SourceLocation &location);

        // Validate a parameter declaration for BYVAL and type restrictions.
        void ValidateParamType(const ParamDecl &param, const SourceLocation &location, bool isExternal = false, bool isDeclaration = false);

        // Validate a FUNCTION/DECLARE return type for BYREF and complex-object restrictions.
        void ValidateFunctionReturnType(const TypeRef &returnType, bool returnByRef, const SourceLocation &location, bool isExternal = false);

        // Compare two procedure parameter or return types for declaration/definition
        // compatibility.  AS ANY matches any type; otherwise the concrete types must be
        // identical.
        [[nodiscard]] bool ProcedureParamTypesMatch(const TypeRef &a, const TypeRef &b) const;
        [[nodiscard]] bool ProcedureReturnTypesMatch(const TypeRef &a, const TypeRef &b) const;

        // Merge a set of procedure parameters into an existing parameter list.
        // `base` is the authoritative definition/real declaration; `other` is the new
        // declaration or definition being checked.  Defaults are collected from both sides.
        // Returns false if the parameter signatures are incompatible.
        [[nodiscard]] bool MergeProcedureParams(const std::string &kind, const std::string &name, std::vector<ParamSpec> &base,
                                                const std::vector<ParamSpec> &other, const SourceLocation &loc);

        // Return a short human-readable description of a parameter's type for diagnostics.
        [[nodiscard]] std::string ParamTypeDescription(const ParamSpec &param) const;

        // Compare two default value expressions.  Both must be constant and evaluate to
        // the same value (after casting to the parameter type) to match.
        [[nodiscard]] bool DefaultValuesMatch(const std::shared_ptr<Expr> &a, const std::shared_ptr<Expr> &b, const TypeRef &paramType);

        // Ensure lvalue is assignable (variable, array element, or member).
        bool CheckLvalue(const Expr &expr);

        // Returns true if the expression denotes a const variable/parameter or a member/index
        // of a const object. Used to reject assignment and non-const BYREF binding.
        [[nodiscard]] bool IsConstExpression(const Expr &expr) const;

        // Check if an expression is valid as a BYREF argument (more lenient than CheckLvalue).
        bool IsByRefArgumentValid(const Expr &expr, const ParamSpec &param, bool isSubCall = false);

        // Returns true if the expression is an lvalue that can be bound to a BYREF
        // parameter: a variable, array element, member, whole-array reference, or
        // BYREF-returning function call. Parentheses are ignored here; callers that
        // need to treat parenthesized expressions as non-modifiable must check
        // expr.parenthesized separately.
        [[nodiscard]] bool IsByRefLvalue(const Expr &expr) const;

        // Returns true if the argument type exactly matches the BYREF parameter type.
        // A mismatch means a temporary copy is required.
        [[nodiscard]] bool TypesMatchForByRef(const TypeRef &paramType, const TypeRef &argType) const;

        // Warn when a BYREF argument is not a direct, type-matching lvalue.
        void WarnByRefTemporary(const Expr *arg, const ParamSpec &param, const SourceLocation &loc);

        // Validate an array argument against an array parameter (user or external).
        // Emits specific diagnostics and returns false on mismatch.
        [[nodiscard]] bool ValidateArrayArgument(const Expr &arg, ParamSpec &param, const std::string &routineName, bool isExternal, const SourceLocation &loc);

        // Helpers for collecting/open-array parameter dimension observations.
        void RecordOpenArrayArgument(const OpenArrayParamKey &target, int32_t concreteCount, const SourceLocation &loc);
        void RecordOpenArrayArgument(const OpenArrayParamKey &target, const OpenArrayParamKey &dependency, const SourceLocation &loc);
        void RecordArrayParamUsage(const OpenArrayParamKey &target, int32_t dimensions, const SourceLocation &loc);
        [[nodiscard]] bool GetCurrentRoutineArrayParamDependency(const Expr &arg, OpenArrayParamKey &out) const;

        // Return the innermost element type of an array type.
        [[nodiscard]] const TypeRef *LeafElementType(const TypeRef &type) const;

        // Return the array TypeRef denoted by an expression, or nullptr.
        [[nodiscard]] const TypeRef *GetExprArrayType(const Expr &expr) const;

        // Return the element type of the array denoted by an expression, or nullptr.
        [[nodiscard]] const TypeRef *GetExprArrayElementType(const Expr &expr) const;

        // Return the number of dimensions of the array denoted by an expression, or -1 if unknown.
        [[nodiscard]] int32_t GetExprArrayDimensionCount(const Expr &expr) const;

        struct LabelContext {
            std::string routine;
            std::unordered_set<std::string> declared;
            std::vector<std::pair<std::string, SourceLocation>> referenced;
        };

        std::vector<LabelContext> labelContexts;

        // Names of arrays that are redimensioned later in the program. These are
        // forced to dynamic storage so REDIM can resize them at runtime.
        std::unordered_set<std::string> redimTargets;
        void CollectRedimTargets(const TranslationUnit &tu);
        void CollectRedimTargetsFromStmt(const Stmt &stmt);

        static std::string CanonicalLabel(std::string_view raw);
        void BeginLabelContext(std::string_view routineName);
        void EndLabelContext();
        void RegisterLabel(std::string_view label, const SourceLocation &loc);
        void RegisterJumpTarget(std::string_view label, const SourceLocation &loc);
    };

} // namespace QBC

namespace QBC {

    inline SemanticAnalyzer::SemanticAnalyzer(DiagnosticSink &sink, SymbolTable &symbols, TypeSystem &types, const SemanticAnalyzerOptions &opts)
        : sink(sink), symbols(symbols), types(types), defaults(), optionBase(0), defaultArraysDynamic(opts.defaultArraysDynamic),
          requireExplicitVariables(opts.requireExplicitVariables), requireExplicitArrays(opts.requireExplicitArrays), isMainModule(opts.isMainModule),
          showWarnings(opts.showWarnings), arrayModeChanges(opts.arrayModeChanges), alignChanges(opts.alignChanges), returnType(nullptr) {}

    inline bool SemanticAnalyzer::ArraysDynamicAt(const SourceLocation &loc) const {
        bool dynamic = defaultArraysDynamic;
        for (const auto &change : arrayModeChanges) {
            if (loc.file == change.first.file && loc.line >= change.first.line) {
                dynamic = change.second;
            }
        }
        return dynamic;
    }

    inline bool SemanticAnalyzer::AlignAt(const SourceLocation &loc) const {
        bool align = false;
        for (const auto &change : alignChanges) {
            if (loc.file == change.first.file && loc.line >= change.first.line) {
                align = change.second;
            }
        }
        return align;
    }

    inline bool SemanticAnalyzer::Analyze(TranslationUnit &tu) {
        openArrayParamObservations.clear();
        openArrayParamDeclMap.clear();
        activeRoutineArrayParams.clear();
        currentRoutineName.clear();

        DeclareBuiltinConstants(symbols);
        CollectRedimTargets(tu);
        HoistDeclarations(tu);
        BeginLabelContext("MAIN");
        for (StmtPtr &stmt : tu.statements) {
            if (stmt) {
                if (!isMainModule) {
                    std::string_view kind = stmt->NodeKind();
                    if (kind != "Dim" && kind != "Const" && kind != "DefType" && kind != "OptionBase" && kind != "SubDef" && kind != "FunctionDef" &&
                        kind != "Declare" && kind != "TypeDef" && kind != "EnumDef" && kind != "Define" && kind != "Common" && kind != "Shared" &&
                        kind != "Data" && kind != "Meta" && kind != "Block") {
                        sink.Error("Executable statements are not allowed at the module level in non-main modules", stmt->location);
                    }
                }
                AnalyzeStmt(*stmt);
            }
        }
        EndLabelContext();
        ResolveOpenArrayParameters();
        ValidateProcedureDeclarations();
        return !sink.HasErrors();
    }

    inline void SemanticAnalyzer::HoistDeclarations(TranslationUnit &tu) {
        int32_t hoistOptionBase = 0; // Track OPTION BASE as seen during hoisting pass

        // Pre-pass: apply module-level DEF* and OPTION BASE statements so that
        // subsequent SUB/FUNCTION/DECLARE hoisting uses the correct default types
        // regardless of source order.
        std::function<void(Stmt &, int)> preProcess = [&](Stmt &stmt, int inRoutine) {
            if (auto *block = dynamic_cast<BlockStmt *>(&stmt)) {
                for (StmtPtr &s : block->body) {
                    if (s) {
                        preProcess(*s, inRoutine);
                    }
                }
                return;
            }

            if (auto *defType = dynamic_cast<DefTypeStmt *>(&stmt)) {
                if (inRoutine == 0) {
                    AnalyzeDefType(*defType);
                }
                return;
            }

            if (auto *define = dynamic_cast<DefineStmt *>(&stmt)) {
                if (inRoutine == 0) {
                    AnalyzeDefine(*define);
                }
                return;
            }

            if (auto *optBase = dynamic_cast<OptionBaseStmt *>(&stmt)) {
                if (inRoutine == 0) {
                    hoistOptionBase = optBase->base;
                }
                return;
            }

            if (auto *ifStmt = dynamic_cast<IfStmt *>(&stmt)) {
                for (IfBranch &branch : ifStmt->branches) {
                    if (branch.body) {
                        preProcess(*branch.body, inRoutine);
                    }
                }
                return;
            }

            if (auto *sel = dynamic_cast<SelectStmt *>(&stmt)) {
                for (CaseClause &c : sel->cases) {
                    if (c.body) {
                        preProcess(*c.body, inRoutine);
                    }
                }
                return;
            }

            if (auto *forStmt = dynamic_cast<ForStmt *>(&stmt)) {
                if (forStmt->body) {
                    preProcess(*forStmt->body, inRoutine);
                }
                return;
            }

            if (auto *doStmt = dynamic_cast<DoLoopStmt *>(&stmt)) {
                if (doStmt->body) {
                    preProcess(*doStmt->body, inRoutine);
                }
                return;
            }

            if (auto *whl = dynamic_cast<WhileStmt *>(&stmt)) {
                if (whl->body) {
                    preProcess(*whl->body, inRoutine);
                }
                return;
            }
        };

        for (StmtPtr &stmt : tu.statements) {
            if (stmt) {
                preProcess(*stmt, 0);
            }
        }

        std::function<void(Stmt &, int, int, const std::string &)> hoist = [&](Stmt &stmt, int inRoutine, int inControl, const std::string &routineKey) {
            if (auto *block = dynamic_cast<BlockStmt *>(&stmt)) {
                for (StmtPtr &s : block->body) {
                    if (s) {
                        hoist(*s, inRoutine, inControl, routineKey);
                    }
                }
                return;
            }

            if (auto *defType = dynamic_cast<DefTypeStmt *>(&stmt)) {
                if (inRoutine == 0) {
                    AnalyzeDefType(*defType);
                }
                return;
            }

            if (auto *define = dynamic_cast<DefineStmt *>(&stmt)) {
                if (inRoutine == 0) {
                    AnalyzeDefine(*define);
                }
                return;
            }

            if (auto *subDef = dynamic_cast<SubDefStmt *>(&stmt)) {
                // Only top-level SUBs are real definitions; nested ones are rejected by analysis.
                // The symbol created here is a placeholder so forward calls resolve; it is
                // replaced with the real signature during AnalyzeSubDef.
                if (inRoutine == 0 && inControl == 0) {
                    if (!symbols.RootScope()->LookupLocal(subDef->name, SymbolKind::Sub)) {
                        Symbol subSymbol(SymbolKind::Sub, subDef->name, nullptr, subDef->location);
                        subSymbol.isPrototype = true;
                        for (const ParamDecl &param : subDef->params) {
                            std::shared_ptr<TypeRef> pType =
                                param.type.kind == TypeRef::Kind::Unknown ? ResolveDefaultType(param.name) : types.Intern(param.type);
                            if (param.isArray && pType && !pType->IsArray()) {
                                pType = types.MakeArray(pType, {}, true);
                            }
                            subSymbol.params.emplace_back(param.name, pType, param.isArray, param.byVal, param.isConst, static_cast<bool>(param.defaultValue),
                                                          param.defaultValue && param.defaultValue->parenthesized, param.arrayDimensions, param.defaultValue);
                        }
                        symbols.RootScope()->Declare(std::move(subSymbol));
                    }
                }
                if (subDef->body) {
                    std::string subKey = SubRoutineKey(subDef->name);
                    hoist(*subDef->body, inRoutine + 1, inControl, subKey);
                }
                return;
            }

            if (auto *fnDef = dynamic_cast<FunctionDefStmt *>(&stmt)) {
                // Only top-level FUNCTIONs are hoisted; DEF FN is handled during analysis.
                // The symbol created here is a placeholder so forward calls resolve; it is
                // replaced with the real signature during AnalyzeFunctionDef.
                if (!fnDef->isDefFn && inRoutine == 0 && inControl == 0) {
                    if (!symbols.RootScope()->LookupLocal(fnDef->name, SymbolKind::Function)) {
                        std::shared_ptr<TypeRef> fnType =
                            fnDef->returnType.kind == TypeRef::Kind::Unknown ? ResolveDefaultType(fnDef->name) : types.Intern(fnDef->returnType);
                        Symbol fnSymbol(SymbolKind::Function, fnDef->name, fnType, fnDef->location);
                        fnSymbol.returnByRef = fnDef->returnByRef;
                        fnSymbol.isDefFn = false;
                        fnSymbol.isPrototype = true;
                        for (const ParamDecl &param : fnDef->params) {
                            std::shared_ptr<TypeRef> pType =
                                param.type.kind == TypeRef::Kind::Unknown ? ResolveDefaultType(param.name) : types.Intern(param.type);
                            if (param.isArray && pType && !pType->IsArray()) {
                                pType = types.MakeArray(pType, {}, true);
                            }
                            fnSymbol.params.emplace_back(param.name, pType, param.isArray, param.byVal, param.isConst, static_cast<bool>(param.defaultValue),
                                                         param.defaultValue && param.defaultValue->parenthesized, param.arrayDimensions, param.defaultValue);
                        }
                        symbols.RootScope()->Declare(std::move(fnSymbol));
                    }
                }
                if (fnDef->body) {
                    TypeRef resolvedReturn = fnDef->returnType;
                    if (resolvedReturn.kind == TypeRef::Kind::Unknown) {
                        resolvedReturn = *ResolveDefaultType(fnDef->name);
                    }
                    std::string fnKey = FunctionRoutineKey(fnDef->name, resolvedReturn);
                    hoist(*fnDef->body, inRoutine + 1, inControl, fnKey);
                }
                return;
            }

            if (auto *decl = dynamic_cast<DeclareStmt *>(&stmt)) {
                const bool isExternal = decl->isLibraryBlock || !decl->lib.empty() || !decl->alias.empty() || decl->isCdecl;
                const SymbolKind declKind = decl->isSub ? SymbolKind::Sub : SymbolKind::Function;
                if (!symbols.RootScope()->LookupLocal(decl->name, declKind)) {
                    std::shared_ptr<TypeRef> declType;
                    if (decl->isSub) {
                        declType = nullptr;
                    } else if (decl->returnType.kind == TypeRef::Kind::Unknown) {
                        declType = ResolveDefaultType(decl->name);
                    } else {
                        declType = types.Intern(decl->returnType);
                    }
                    Symbol symbol(declKind, decl->name, declType, decl->location);
                    symbol.originalName = decl->name;
                    symbol.isExternal = isExternal;
                    symbol.libName = decl->lib;
                    symbol.aliasName = decl->alias;
                    symbol.isStaticLib = decl->isStaticLib;
                    symbol.isDynamicLib = decl->isDynamicLib;
                    symbol.isCustomTypeLib = decl->isCustomTypeLib;
                    symbol.isLibraryBlock = decl->isLibraryBlock;
                    for (const ParamDecl &param : decl->params) {
                        std::shared_ptr<TypeRef> pType = param.type.kind == TypeRef::Kind::Unknown ? ResolveDefaultType(param.name) : types.Intern(param.type);
                        if (param.isArray && pType && !pType->IsArray()) {
                            pType = types.MakeArray(pType, {}, true);
                        }
                        symbol.params.emplace_back(param.name, pType, param.isArray, param.byVal, param.isConst, static_cast<bool>(param.defaultValue),
                                                   param.defaultValue && param.defaultValue->parenthesized, param.arrayDimensions, param.defaultValue);
                    }
                    symbols.RootScope()->Declare(std::move(symbol));
                }
                return;
            }

            if (auto *optBase = dynamic_cast<OptionBaseStmt *>(&stmt)) {
                hoistOptionBase = optBase->base;
                return;
            }

            if (auto *ifStmt = dynamic_cast<IfStmt *>(&stmt)) {
                for (IfBranch &branch : ifStmt->branches) {
                    if (branch.body) {
                        hoist(*branch.body, inRoutine, inControl + 1, routineKey);
                    }
                }
                return;
            }

            if (auto *sel = dynamic_cast<SelectStmt *>(&stmt)) {
                for (CaseClause &c : sel->cases) {
                    if (c.body) {
                        hoist(*c.body, inRoutine, inControl + 1, routineKey);
                    }
                }
                return;
            }

            if (auto *forStmt = dynamic_cast<ForStmt *>(&stmt)) {
                if (forStmt->body) {
                    hoist(*forStmt->body, inRoutine, inControl + 1, routineKey);
                }
                return;
            }

            if (auto *doStmt = dynamic_cast<DoLoopStmt *>(&stmt)) {
                if (doStmt->body) {
                    hoist(*doStmt->body, inRoutine, inControl + 1, routineKey);
                }
                return;
            }

            if (auto *whl = dynamic_cast<WhileStmt *>(&stmt)) {
                if (whl->body) {
                    hoist(*whl->body, inRoutine, inControl + 1, routineKey);
                }
                return;
            }

            if (auto *typeDef = dynamic_cast<TypeDefStmt *>(&stmt)) {
                UserTypeInfo info;
                std::string typeKey = QBX::String::ToUpper(typeDef->name);
                if (!routineKey.empty()) {
                    typeKey = MangleLocalTypeName(routineKey, typeDef->name);
                }
                typeDef->resolvedTypeName = typeKey;
                info.name = typeKey;
                if (typeDef->packing == TypePacking::Default) {
                    info.packing = AlignAt(typeDef->location) ? TypePacking::Aligned : TypePacking::Packed;
                } else {
                    info.packing = typeDef->packing;
                }
                if (types.FindEnum(typeKey)) {
                    sink.Error("Duplicate definition of '" + typeDef->name + "'", typeDef->location);
                }
                for (const TypeField &field : typeDef->fields) {
                    UserTypeField userField;
                    userField.name = field.name;
                    std::shared_ptr<TypeRef> baseType = types.Intern(field.type);
                    if (!field.dimensions.empty()) {
                        std::vector<TypeRef::Dimension> dims;
                        dims.reserve(field.dimensions.size());
                        bool hasUnspecified = false;
                        bool allBoundsKnown = true;
                        for (const TypeField::DimensionSpec &dim : field.dimensions) {
                            int64_t lower = 0;
                            int64_t upper = 0;
                            if (dim.unspecified) {
                                hasUnspecified = true;
                                allBoundsKnown = false;
                                upper = static_cast<int64_t>(hoistOptionBase) - 1LL;
                            }
                            dims.push_back(TypeRef::Dimension{lower, upper});
                        }
                        if (field.isStatic && field.isDynamic) {
                            sink.Error("TYPE array field cannot be both _STATIC and _DYNAMIC", typeDef->location);
                        }
                        if (field.isStatic && hasUnspecified) {
                            sink.Error("_STATIC TYPE array fields must specify explicit bounds", typeDef->location);
                        }
                        const bool defaultDynamic = ArraysDynamicAt(typeDef->location);
                        const bool wantsStatic = field.isStatic || (!field.isDynamic && !hasUnspecified && allBoundsKnown && !defaultDynamic);
                        const bool isDynamic = field.isDynamic || hasUnspecified || (!wantsStatic && defaultDynamic);
                        userField.type = types.MakeArray(baseType, std::move(dims), isDynamic);
                    } else {
                        userField.type = baseType;
                    }
                    info.fields.push_back(std::move(userField));
                }
                types.RegisterUserType(std::move(info));
                return;
            }

            if (auto *enumDef = dynamic_cast<EnumDefStmt *>(&stmt)) {
                std::string enumKey = QBX::String::ToUpper(enumDef->name);
                if (types.FindEnum(enumKey) || types.FindUserType(enumKey)) {
                    sink.Error("Duplicate definition of enum '" + enumDef->name + "'", enumDef->location);
                    return;
                }

                if (!enumDef->underlyingType.IsInteger()) {
                    sink.Error("Enum underlying type must be an integer type", enumDef->location);
                    enumDef->underlyingType = *BuiltinType::Long();
                }

                EnumInfo info;
                info.name = enumDef->name;
                info.underlyingType = types.Intern(enumDef->underlyingType);
                info.location = enumDef->location;

                int64_t nextValue = 0;
                uint64_t nextUintValue = 0;
                bool isUnsigned = enumDef->underlyingType.IsUnsigned();
                std::unordered_set<std::string> seenMembers;

                types.RegisterEnum(info);

                for (auto &member : enumDef->members) {
                    std::string mUpper = QBX::String::ToUpper(member.name);
                    if (seenMembers.count(mUpper)) {
                        sink.Error("Duplicate enum member '" + member.name + "' in enum '" + enumDef->name + "'", member.location);
                    } else {
                        seenMembers.insert(mUpper);
                    }

                    if (member.valueExpr) {
                        ConstValue val;
                        if (EvalConstExpr(*member.valueExpr, val)) {
                            if (val.isString || val.isFloat) {
                                sink.Error("Value for enum member '" + member.name + "' must be an integer constant", member.location);
                            } else {
                                val = CastConstValue(val, enumDef->underlyingType);
                                member.evaluatedValue = val.intValue;
                                member.evaluatedUint = val.uintValue;
                                member.isUnsigned = isUnsigned;
                                nextValue = val.intValue + 1;
                                nextUintValue = val.uintValue + 1;
                            }
                        }
                    } else {
                        member.evaluatedValue = nextValue;
                        member.evaluatedUint = nextUintValue;
                        member.isUnsigned = isUnsigned;
                        nextValue++;
                        nextUintValue++;
                    }

                    EnumMemberInfo mInfo;
                    mInfo.name = member.name;
                    mInfo.value = member.evaluatedValue;
                    mInfo.uintValue = member.evaluatedUint;
                    mInfo.isUnsigned = isUnsigned;
                    mInfo.location = member.location;
                    info.members.push_back(std::move(mInfo));
                    types.RegisterEnum(info);
                }
                return;
            }
        };

        hoistOptionBase = 0;
        defaults = DefaultTypeTable();

        for (StmtPtr &stmt : tu.statements) {
            if (stmt) {
                hoist(*stmt, 0, 0, "");
            }
        }
        // Hoisting uses OPTION BASE only to register TYPE layouts in source order.
        // The main analysis pass must still start at QB's default and apply
        // OPTION BASE and DEF* only to later statements.
        optionBase = 0;
        defaults = DefaultTypeTable();
    }

    inline void SemanticAnalyzer::AnalyzeLock(LockStmt &stmt) {
        if (stmt.fileNumber) {
            AnalyzeExpr(*stmt.fileNumber);
            if (stmt.fileNumber->type && !stmt.fileNumber->type->IsNumeric() && stmt.fileNumber->type->kind != TypeRef::Kind::Offset &&
                stmt.fileNumber->type->kind != TypeRef::Kind::UnsignedOffset) {
                sink.Error(std::string("Type mismatch: file number in ") + (stmt.isUnlock ? "UNLOCK" : "LOCK") + " statement must be numeric",
                           stmt.fileNumber->location);
            }
        }
        if (stmt.startRecord) {
            AnalyzeExpr(*stmt.startRecord);
            if (stmt.startRecord->type && !stmt.startRecord->type->IsNumeric() && stmt.startRecord->type->kind != TypeRef::Kind::Offset &&
                stmt.startRecord->type->kind != TypeRef::Kind::UnsignedOffset) {
                sink.Error(std::string("Type mismatch: record number in ") + (stmt.isUnlock ? "UNLOCK" : "LOCK") + " statement must be numeric",
                           stmt.startRecord->location);
            }
        }
        if (stmt.endRecord) {
            AnalyzeExpr(*stmt.endRecord);
            if (stmt.endRecord->type && !stmt.endRecord->type->IsNumeric() && stmt.endRecord->type->kind != TypeRef::Kind::Offset &&
                stmt.endRecord->type->kind != TypeRef::Kind::UnsignedOffset) {
                sink.Error(std::string("Type mismatch: record number in ") + (stmt.isUnlock ? "UNLOCK" : "LOCK") + " statement must be numeric",
                           stmt.endRecord->location);
            }
        }
    }

    inline void SemanticAnalyzer::AnalyzeKey(KeyStmt &stmt) {
        if (stmt.n)
            AnalyzeExpr(*stmt.n);
        if (stmt.stringExpr)
            AnalyzeExpr(*stmt.stringExpr);
        sink.Error("KEY event and soft-key statements are not supported", stmt.location);
    }

    inline void SemanticAnalyzer::AnalyzeOnEvent(OnEventStmt &stmt) {
        if (stmt.n)
            AnalyzeExpr(*stmt.n);
        if (stmt.interval)
            AnalyzeExpr(*stmt.interval);
        if (stmt.eventType == OnEventStmt::EventType::Signal) {
            if (stmt.n && (!stmt.n->type || !stmt.n->type->IsNumeric())) {
                sink.Error("SIGNAL number must be a numeric value", stmt.n->location);
            }
            if (!stmt.label.empty() && stmt.label != "0") {
                if (!labelContexts.empty()) {
                    std::string canonical = CanonicalLabel(stmt.label);
                    if (!canonical.empty()) {
                        labelContexts.front().referenced.push_back({canonical, stmt.location});
                    }
                }
            }
        } else if (stmt.eventType == OnEventStmt::EventType::UEvent) {
            if (stmt.n && (!stmt.n->type || !stmt.n->type->IsNumeric())) {
                sink.Error("UEVENT channel must be a numeric value", stmt.n->location);
            }
            if (!stmt.label.empty() && stmt.label != "0") {
                if (!labelContexts.empty()) {
                    std::string canonical = CanonicalLabel(stmt.label);
                    if (!canonical.empty()) {
                        labelContexts.front().referenced.push_back({canonical, stmt.location});
                    }
                }
            }
        } else if (stmt.eventType == OnEventStmt::EventType::Pen) {
            if (stmt.n && stmt.n->type && !stmt.n->type->IsNumeric()) {
                sink.Error("Type mismatch: PEN event index must be numeric", stmt.n->location);
            }
        } else if (stmt.eventType == OnEventStmt::EventType::Com) {
            if (stmt.n && stmt.n->type && !stmt.n->type->IsNumeric()) {
                sink.Error("Type mismatch: COM port number must be numeric", stmt.n->location);
            }
        } else if (stmt.eventType == OnEventStmt::EventType::Strig) {
            if (stmt.n && stmt.n->type && !stmt.n->type->IsNumeric()) {
                sink.Error("Type mismatch: STRIG button index must be numeric", stmt.n->location);
            }
            if (!stmt.label.empty() && stmt.label != "0") {
                RegisterJumpTarget(stmt.label, stmt.location);
            }
        } else if (stmt.eventType == OnEventStmt::EventType::Key) {
            sink.Error("ON KEY event trapping is not supported", stmt.location);
        } else if (stmt.eventType == OnEventStmt::EventType::Play) {
            sink.Error("ON PLAY event trapping is not supported", stmt.location);
        }
    }

    inline void SemanticAnalyzer::AnalyzeStmt(Stmt &stmt) {
        if (auto *block = dynamic_cast<BlockStmt *>(&stmt)) {
            AnalyzeBlock(*block);
        } else if (auto *dim = dynamic_cast<DimStmt *>(&stmt)) {
            AnalyzeDim(*dim);
        } else if (dynamic_cast<MetaStmt *>(&stmt)) {
            // Parsed metadata-style statements (for example _DEFINE) are no-ops.
        } else if (auto *opt = dynamic_cast<OptionBaseStmt *>(&stmt)) {
            AnalyzeOptionBase(*opt);
        } else if (auto *cst = dynamic_cast<ConstStmt *>(&stmt)) {
            AnalyzeConst(*cst);
        } else if (auto *def = dynamic_cast<DefTypeStmt *>(&stmt)) {
            AnalyzeDefType(*def);
        } else if (auto *define = dynamic_cast<DefineStmt *>(&stmt)) {
            AnalyzeDefine(*define);
        } else if (auto *defSeg = dynamic_cast<DefSegStmt *>(&stmt)) {
            if (defSeg->segment) {
                AnalyzeExpr(*defSeg->segment);
            }
        } else if (auto *draw = dynamic_cast<DrawStmt *>(&stmt)) {
            AnalyzeDraw(*draw);

        } else if (auto *lock = dynamic_cast<LockStmt *>(&stmt)) {
            AnalyzeLock(*lock);
        } else if (auto *key = dynamic_cast<KeyStmt *>(&stmt)) {
            AnalyzeKey(*key);
        } else if (auto *onEvent = dynamic_cast<OnEventStmt *>(&stmt)) {
            AnalyzeOnEvent(*onEvent);
        } else if (auto *print = dynamic_cast<PrintStmt *>(&stmt)) {
            AnalyzePrint(*print);
        } else if (auto *assign = dynamic_cast<AssignStmt *>(&stmt)) {
            AnalyzeAssign(*assign);
        } else if (auto *call = dynamic_cast<CallStmt *>(&stmt)) {
            AnalyzeCallStmt(*call);
        } else if (auto *label = dynamic_cast<LabelStmt *>(&stmt)) {
            AnalyzeLabel(*label);
        } else if (auto *gt = dynamic_cast<GotoStmt *>(&stmt)) {
            AnalyzeGoto(*gt);
        } else if (auto *onGoto = dynamic_cast<OnGotoStmt *>(&stmt)) {
            AnalyzeOnGoto(*onGoto);
        } else if (auto *onError = dynamic_cast<OnErrorStmt *>(&stmt)) {
            AnalyzeOnError(*onError);
        } else if (auto *assertStmt = dynamic_cast<AssertStmt *>(&stmt)) {
            AnalyzeAssert(*assertStmt);
        } else if (auto *timer = dynamic_cast<TimerStmt *>(&stmt)) {
            AnalyzeTimer(*timer);
        } else if (auto *sig = dynamic_cast<SignalStmt *>(&stmt)) {
            AnalyzeSignal(*sig);
        } else if (auto *rsig = dynamic_cast<RaiseSignalStmt *>(&stmt)) {
            AnalyzeRaiseSignal(*rsig);
        } else if (auto *uev = dynamic_cast<UEventStmt *>(&stmt)) {
            AnalyzeUEvent(*uev);
        } else if (auto *suev = dynamic_cast<SetUEventStmt *>(&stmt)) {
            AnalyzeSetUEvent(*suev);
        } else if (auto *ifStmt = dynamic_cast<IfStmt *>(&stmt)) {
            AnalyzeIf(*ifStmt);
        } else if (auto *selectStmt = dynamic_cast<SelectStmt *>(&stmt)) {
            AnalyzeSelect(*selectStmt);
        } else if (auto *forStmt = dynamic_cast<ForStmt *>(&stmt)) {
            AnalyzeFor(*forStmt);
        } else if (auto *doLoop = dynamic_cast<DoLoopStmt *>(&stmt)) {
            AnalyzeDoLoop(*doLoop);
        } else if (auto *whl = dynamic_cast<WhileStmt *>(&stmt)) {
            AnalyzeWhile(*whl);
        } else if (auto *sub = dynamic_cast<SubDefStmt *>(&stmt)) {
            AnalyzeSubDef(*sub);
        } else if (auto *fn = dynamic_cast<FunctionDefStmt *>(&stmt)) {
            AnalyzeFunctionDef(*fn);
        } else if (auto *decl = dynamic_cast<DeclareStmt *>(&stmt)) {
            AnalyzeDeclare(*decl);
        } else if (auto *typeDef = dynamic_cast<TypeDefStmt *>(&stmt)) {
            AnalyzeTypeDef(*typeDef);
        } else if (auto *enumDef = dynamic_cast<EnumDefStmt *>(&stmt)) {
            AnalyzeEnumDef(*enumDef);
        } else if (auto *outStmt = dynamic_cast<OutStmt *>(&stmt)) {
            AnalyzeOut(*outStmt);
        } else if (auto *runStmt = dynamic_cast<RunStmt *>(&stmt)) {
            AnalyzeRun(*runStmt);
        } else if (auto *chainStmt = dynamic_cast<ChainStmt *>(&stmt)) {
            AnalyzeChain(*chainStmt);
        } else if (auto *input = dynamic_cast<InputStmt *>(&stmt)) {
            AnalyzeInput(*input);
        } else if (auto *open = dynamic_cast<OpenStmt *>(&stmt)) {
            AnalyzeOpen(*open);
        } else if (auto *close = dynamic_cast<CloseStmt *>(&stmt)) {
            AnalyzeClose(*close);
        } else if (auto *getPut = dynamic_cast<GetPutStmt *>(&stmt)) {
            AnalyzeGetPut(*getPut);
        } else if (auto *eraseStmt = dynamic_cast<EraseStmt *>(&stmt)) {
            AnalyzeErase(*eraseStmt);
        } else if (auto *lineStmt = dynamic_cast<LineStmt *>(&stmt)) {
            AnalyzeGraphicsLine(*lineStmt);
        } else if (auto *circleStmt = dynamic_cast<CircleStmt *>(&stmt)) {
            AnalyzeCircle(*circleStmt);
        } else if (auto *paintStmt = dynamic_cast<PaintStmt *>(&stmt)) {
            AnalyzePaint(*paintStmt);
        } else if (auto *paletteStmt = dynamic_cast<PaletteStmt *>(&stmt)) {
            AnalyzePalette(*paletteStmt);
        } else if (auto *psetStmt = dynamic_cast<PsetStmt *>(&stmt)) {
            AnalyzePset(*psetStmt);
        } else if (auto *windowStmt = dynamic_cast<WindowStmt *>(&stmt)) {
            AnalyzeWindow(*windowStmt);
        } else if (auto *viewStmt = dynamic_cast<ViewStmt *>(&stmt)) {
            AnalyzeView(*viewStmt);
        } else if (auto *viewPrintStmt = dynamic_cast<ViewPrintStmt *>(&stmt)) {
            AnalyzeViewPrint(*viewPrintStmt);
        } else if (auto *mapTriangleStmt = dynamic_cast<MapTriangleStmt *>(&stmt)) {
            AnalyzeMapTriangle(*mapTriangleStmt);
        } else if (auto *depthBufferStmt = dynamic_cast<DepthBufferStmt *>(&stmt)) {
            AnalyzeDepthBuffer(*depthBufferStmt);
        } else if (auto *putImageStmt = dynamic_cast<PutImageStmt *>(&stmt)) {
            AnalyzePutImage(*putImageStmt);
        } else if (auto *readStmt = dynamic_cast<ReadStmt *>(&stmt)) {
            AnalyzeRead(*readStmt);
        } else if (auto *dataStmt = dynamic_cast<DataStmt *>(&stmt)) {
            AnalyzeData(*dataStmt);
        } else if (auto *restoreStmt = dynamic_cast<RestoreStmt *>(&stmt)) {
            (void)restoreStmt;
        } else if (auto *commonStmt = dynamic_cast<CommonStmt *>(&stmt)) {
            AnalyzeCommon(*commonStmt);
        } else if (auto *sharedStmt = dynamic_cast<SharedStmt *>(&stmt)) {
            AnalyzeShared(*sharedStmt);
        } else if (auto *swapStmt = dynamic_cast<SwapStmt *>(&stmt)) {
            AnalyzeSwap(*swapStmt);
        } else if (auto *gosubStmt = dynamic_cast<GosubStmt *>(&stmt)) {
            AnalyzeGosub(*gosubStmt);
        } else if (auto *returnStmt = dynamic_cast<ReturnStmt *>(&stmt)) {
            AnalyzeReturn(*returnStmt);
        } else if (auto *endStmt = dynamic_cast<EndStmt *>(&stmt)) {
            if (endStmt->exitCode.has_value() && endStmt->exitCode.value()) {
                AnalyzeExpr(*endStmt->exitCode.value());
            }
        } else if (auto *sysStmt = dynamic_cast<SystemStmt *>(&stmt)) {
            if (sysStmt->exitCode.has_value() && sysStmt->exitCode.value()) {
                AnalyzeExpr(*sysStmt->exitCode.value());
            }
        } else if (auto *field = dynamic_cast<FieldStmt *>(&stmt)) {
            AnalyzeField(*field);
        } else if (auto *lset = dynamic_cast<LSetStmt *>(&stmt)) {
            AnalyzeLSet(*lset);
        } else if (auto *mid = dynamic_cast<MidStmt *>(&stmt)) {
            AnalyzeMidStmt(*mid);
        } else if (auto *asc = dynamic_cast<AscStmt *>(&stmt)) {
            AnalyzeAscStmt(*asc);
        }
    }

    inline void SemanticAnalyzer::CollectRedimTargets(const TranslationUnit &tu) {
        for (const StmtPtr &stmt : tu.statements) {
            if (stmt) {
                CollectRedimTargetsFromStmt(*stmt);
            }
        }
    }

    inline void SemanticAnalyzer::CollectRedimTargetsFromStmt(const Stmt &stmt) {
        if (auto *dim = dynamic_cast<const DimStmt *>(&stmt)) {
            if (dim->isRedim) {
                for (const DimDecl &decl : dim->decls) {
                    if (!decl.memberObject && !decl.name.empty()) {
                        redimTargets.insert(QBX::String::ToUpper(decl.name));
                    }
                }
            }
            return;
        }
        if (auto *block = dynamic_cast<const BlockStmt *>(&stmt)) {
            for (const StmtPtr &s : block->body) {
                if (s) {
                    CollectRedimTargetsFromStmt(*s);
                }
            }
            return;
        }
        if (auto *sub = dynamic_cast<const SubDefStmt *>(&stmt)) {
            if (sub->body) {
                CollectRedimTargetsFromStmt(*sub->body);
            }
            return;
        }
        if (auto *fn = dynamic_cast<const FunctionDefStmt *>(&stmt)) {
            if (fn->body) {
                CollectRedimTargetsFromStmt(*fn->body);
            }
            return;
        }
    }

    inline void SemanticAnalyzer::AnalyzeOptionBase(OptionBaseStmt &opt) {
        if (opt.base != 0 && opt.base != 1) {
            sink.Error("OPTION BASE value must be 0 or 1", opt.location);
            opt.base = 0;
        }
        optionBase = opt.base;
    }

    inline void SemanticAnalyzer::AnalyzeBlock(BlockStmt &block) {
        ++controlBlockDepth;
        for (StmtPtr &stmt : block.body) {
            if (stmt) {
                AnalyzeStmt(*stmt);
            }
        }
        --controlBlockDepth;
    }

    inline std::shared_ptr<TypeRef> SemanticAnalyzer::ResolveDefaultType(std::string_view name) const {
        if (name.empty()) {
            return BuiltinType::Single();
        }

        if (std::shared_ptr<TypeRef> t = TypeRefFromSuffix(name)) {
            return t;
        }
        return defaults.For(static_cast<char>(name.front()));
    }

    inline std::shared_ptr<TypeRef> SemanticAnalyzer::ResolveMathReturnType(BuiltinId builtinId, const std::vector<ExprPtr> &args) const {
        switch (builtinId) {
        case BuiltinId::Sgn:
            return BuiltinType::Long();

        case BuiltinId::Pi: {
            if (!args.empty() && args[0] && args[0]->type && args[0]->type->IsFloatingPoint()) {
                return args[0]->type;
            }
            if (!args.empty() && args[0] && args[0]->type && args[0]->type->IsNumeric()) {
                return BuiltinType::Double();
            }
            return BuiltinType::Double();
        }

        case BuiltinId::Atan2:
        case BuiltinId::Hypot: {
            if (args.size() >= 2 && args[0] && args[1] && args[0]->type && args[1]->type) {
                const TypeRef &lhs = *args[0]->type;
                const TypeRef &rhs = *args[1]->type;
                if (lhs.IsFloatingPoint() && rhs.IsFloatingPoint()) {
                    return types.NumericRank(lhs) >= types.NumericRank(rhs) ? args[0]->type : args[1]->type;
                }
                if (lhs.IsFloatingPoint()) {
                    return args[0]->type;
                }
                if (rhs.IsFloatingPoint()) {
                    return args[1]->type;
                }
                if (lhs.IsNumeric() && rhs.IsNumeric()) {
                    return BuiltinType::Double();
                }
            }
            return BuiltinType::Double();
        }

        case BuiltinId::Abs:
        case BuiltinId::Int:
        case BuiltinId::Fix: {
            if (!args.empty() && args[0] && args[0]->type) {
                return args[0]->type;
            }
            return BuiltinType::Single();
        }

        case BuiltinId::Round:
        case BuiltinId::Ceil: {
            if (!args.empty() && args[0] && args[0]->type && args[0]->type->IsFloatingPoint()) {
                return args[0]->type;
            }
            return BuiltinType::Double();
        }

        // Inverse trigonometric / hyperbolic functions always produce at least
        // DOUBLE precision, even when called with a SINGLE argument.
        case BuiltinId::ACos:
        case BuiltinId::ACosh:
        case BuiltinId::ASin:
        case BuiltinId::ASinh:
        case BuiltinId::ATanh:
        case BuiltinId::ArcSec:
        case BuiltinId::ArcCot:
        case BuiltinId::ArcCsc: {
            if (!args.empty() && args[0] && args[0]->type) {
                if (args[0]->type->IsFloatingPoint() && types.NumericRank(*args[0]->type) >= types.NumericRank(*BuiltinType::Double())) {
                    return args[0]->type;
                }
                if (args[0]->type->IsNumeric()) {
                    return BuiltinType::Double();
                }
            }
            return BuiltinType::Double();
        }

        case BuiltinId::Sin:
        case BuiltinId::Cos:
        case BuiltinId::Cosh:
        case BuiltinId::Tan:
        case BuiltinId::Atn:
        case BuiltinId::Log:
        case BuiltinId::Exp:
        case BuiltinId::Sqrt:
        case BuiltinId::Sec:
        case BuiltinId::Csc:
        case BuiltinId::Cot:
        case BuiltinId::Sech:
        case BuiltinId::Sinh:
        case BuiltinId::Tanh:
        case BuiltinId::Csch:
        case BuiltinId::Coth:
        case BuiltinId::D2R:
        case BuiltinId::D2G:
        case BuiltinId::R2D:
        case BuiltinId::R2G:
        case BuiltinId::G2D:
        case BuiltinId::G2R: {
            if (!args.empty() && args[0] && args[0]->type) {
                if (args[0]->type->IsFloatingPoint()) {
                    return args[0]->type;
                }
                if (args[0]->type->IsNumeric()) {
                    return BuiltinType::Double();
                }
            }
            return BuiltinType::Double();
        }

        case BuiltinId::Val: {
            if (args.size() >= 2 && args[1]) {
                if (auto *typeLit = dynamic_cast<TypeLiteralExpr *>(args[1].get())) {
                    return typeLit->type ? typeLit->type : types.Intern(typeLit->typeValue);
                }
            }
            return BuiltinType::Double();
        }

        case BuiltinId::Min:
        case BuiltinId::Max:
        case BuiltinId::Clamp: {
            return CommonMathType(args);
        }

        default:
            return nullptr;
        }
    }

    inline std::shared_ptr<TypeRef> SemanticAnalyzer::CommonMathType(const std::vector<ExprPtr> &args) const {
        std::shared_ptr<TypeRef> result = BuiltinType::Single();
        bool hasResult = false;
        for (const ExprPtr &arg : args) {
            if (!arg || !arg->type || !arg->type->IsNumeric()) {
                continue;
            }

            std::shared_ptr<TypeRef> candidate = arg->type;
            // Small integer types are promoted to LONG for mixed-type arithmetic.
            if (candidate->IsInteger()) {
                switch (candidate->kind) {
                case TypeRef::Kind::Byte:
                case TypeRef::Kind::UnsignedByte:
                case TypeRef::Kind::Integer:
                case TypeRef::Kind::UnsignedInteger:
                case TypeRef::Kind::Long:
                    candidate = BuiltinType::Long();
                    break;
                case TypeRef::Kind::UnsignedLong:
                    candidate = BuiltinType::UnsignedLong();
                    break;
                case TypeRef::Kind::Integer64:
                case TypeRef::Kind::Offset:
                    candidate = BuiltinType::Integer64();
                    break;
                case TypeRef::Kind::UnsignedInteger64:
                case TypeRef::Kind::UnsignedOffset:
                    candidate = BuiltinType::UnsignedInt64();
                    break;
                default:
                    break;
                }
            }

            if (!hasResult) {
                result = candidate;
                hasResult = true;
                continue;
            }

            const int rankA = types.NumericRank(*result);
            const int rankB = types.NumericRank(*candidate);
            if (rankB > rankA) {
                result = candidate;
            } else if (rankB == rankA && !result->IsUnsigned() && candidate->IsUnsigned()) {
                result = candidate;
            }
        }
        return result;
    }

    inline bool SemanticAnalyzer::IsSingleLeadingUnderscore(std::string_view name) {
        if (name.empty() || name[0] != '_') {
            return false;
        }
        return name.size() == 1 || name[1] != '_';
    }

    inline bool SemanticAnalyzer::IsReservedInternalName(std::string_view name) const {
        if (!IsSingleLeadingUnderscore(name)) {
            return false;
        }

        // Only symbols explicitly registered in the symbol table (for example
        // compiler built-in constants such as _TRUE or _GL_*) may resolve via
        // identifier lookup. Unimplemented or statement-only '_' keywords must
        // not masquerade as implicit variables.
        return symbols.Lookup(name) != nullptr;
    }

    inline bool SemanticAnalyzer::IsStringBuiltinBase(std::string_view name) const {
        return Builtins::Get().IsStringBuiltinBase(StripTypeSuffix(name));
    }

    inline std::string SemanticAnalyzer::SubRoutineKey(std::string_view name) {
        return "SUB_" + QBX::String::ToUpperIdentifier(name);
    }

    inline std::string SemanticAnalyzer::FunctionRoutineKey(std::string_view name, const TypeRef &returnType) {
        std::string typePart;
        switch (returnType.kind) {
        case TypeRef::Kind::Integer:
            typePart = "INT16";
            break;
        case TypeRef::Kind::Long:
            typePart = "INT32";
            break;
        case TypeRef::Kind::Integer64:
            typePart = "INT64";
            break;
        case TypeRef::Kind::Single:
            typePart = "FLOAT32";
            break;
        case TypeRef::Kind::Double:
            typePart = "FLOAT64";
            break;
        case TypeRef::Kind::Float:
            typePart = "FLOAT80";
            break;
        case TypeRef::Kind::String:
            typePart = "STRING";
            break;
        case TypeRef::Kind::FixedString:
            typePart = "STRING";
            break;
        case TypeRef::Kind::Byte:
            typePart = "INT8";
            break;
        case TypeRef::Kind::UnsignedByte:
            typePart = "UINT8";
            break;
        case TypeRef::Kind::UnsignedInteger:
            typePart = "UINT16";
            break;
        case TypeRef::Kind::UnsignedLong:
            typePart = "UINT32";
            break;
        case TypeRef::Kind::UnsignedInteger64:
            typePart = "UINT64";
            break;
        case TypeRef::Kind::Offset:
            typePart = "OFFSET";
            break;
        case TypeRef::Kind::UnsignedOffset:
            typePart = "UOFFSET";
            break;
        case TypeRef::Kind::Bit:
            typePart = "SBIT";
            break;
        case TypeRef::Kind::UnsignedBit:
            typePart = "UBIT";
            break;
        case TypeRef::Kind::Mem:
            typePart = "MEM";
            break;
        case TypeRef::Kind::UserType:
            typePart = "TYPE";
            break;
        default:
            typePart = "UNKNOWN";
            break;
        }
        return "FUNC_" + typePart + "_" + QBX::String::ToUpperIdentifier(name);
    }

    inline std::string SemanticAnalyzer::MangleLocalTypeName(std::string_view routineKey, std::string_view typeName) {
        return std::string("_QBX_LOCAL_") + std::string(routineKey) + "_" + QBX::String::ToUpperIdentifier(typeName);
    }

    inline std::string SemanticAnalyzer::ResolveUserType(std::string_view name) const {
        std::string upper = QBX::String::ToUpper(name);
        if (!currentRoutineKey.empty()) {
            std::string local = MangleLocalTypeName(currentRoutineKey, upper);
            if (types.FindUserType(local)) {
                return local;
            }
        }
        if (types.FindUserType(upper)) {
            return upper;
        }
        return {};
    }

    inline void SemanticAnalyzer::ResolveTypeRef(TypeRef &ref) const {
        if (ref.kind == TypeRef::Kind::UserType) {
            std::string upper = QBX::String::ToUpper(ref.userTypeName);
            if (const EnumInfo *enumInfo = types.FindEnum(upper)) {
                ref.kind = TypeRef::Kind::Enum;
                ref.userTypeName = enumInfo->name;
                ref.elementType = enumInfo->underlyingType;
                return;
            }
            std::string resolved = ResolveUserType(ref.userTypeName);
            if (!resolved.empty()) {
                ref.userTypeName = std::move(resolved);
            }
        }
    }

    inline bool SemanticAnalyzer::ValidateUserIdentifier(std::string_view name, const SourceLocation &location) {
        if (IsSingleLeadingUnderscore(name)) {
            sink.Error("Identifier '" + std::string(name) + "' is reserved for internal use; user identifiers may not begin with a single underscore",
                       location);
            return false;
        }
        if (IsStringBuiltinBase(name)) {
            sink.Error("Identifier '" + std::string(name) + "' is reserved for a string built-in; use the trailing '$' suffix", location);
            return false;
        }

        std::string stripped = std::string(StripTypeSuffix(name));
        std::string upper = QBX::String::ToUpper(stripped);
        if (Builtins::Get().Lookup(upper) != nullptr || Builtins::Get().Lookup(upper + "$") != nullptr || KeywordFromName(upper) != TokenKind::Identifier) {
            sink.Error("Identifier '" + std::string(name) + "' is a reserved keyword", location);
            return false;
        }
        return true;
    }

    inline void SemanticAnalyzer::ValidateParamType(const ParamDecl &param, const SourceLocation &location, bool isExternal, bool isDeclaration) {
        (void)isExternal;
        if (param.isArray && param.byVal) {
            sink.Error("Array parameter '" + param.name + "' cannot be passed BYVAL", location);
        }
        if (param.byVal && !param.isArray && param.type.kind == TypeRef::Kind::UserType) {
            if (types.ContainsArrayOrDynamicString(param.type)) {
                sink.Error("BYVAL parameter '" + param.name + "' type contains an array or dynamic string", location);
            }
        }
        if (param.type.kind == TypeRef::Kind::Any) {
            if (!isDeclaration) {
                sink.Error("Parameter '" + param.name + "' cannot have type 'ANY' in a procedure definition", location);
            } else if (param.byVal) {
                sink.Error("Parameter '" + param.name + "' cannot be passed BYVAL with type 'ANY'", location);
            }
        }
    }

    inline void SemanticAnalyzer::ValidateFunctionReturnType(const TypeRef &returnType, bool returnByRef, const SourceLocation &location, bool isExternal) {
        (void)returnByRef;
        if (returnType.kind == TypeRef::Kind::Any) {
            sink.Error("FUNCTION return type cannot be 'ANY'", location);
            return;
        }
        if (returnType.IsArray()) {
            sink.Error("FUNCTION return type cannot be an array", location);
            return;
        }
        if (isExternal && returnType.kind == TypeRef::Kind::UserType) {
            if (types.ContainsArrayOrDynamicString(returnType)) {
                sink.Error("External FUNCTION return type cannot be a UDT containing arrays or dynamic strings", location);
            }
        }
    }

    inline void SemanticAnalyzer::GenerateArrayInitAssignments(ExprPtr expr, const std::string &arrayName, const TypeRef &arrayType,
                                                               std::vector<int64_t> currentIndices, std::vector<StmtPtr> &assignments, SourceLocation loc) {
        std::size_t dimIndex = currentIndices.size();
        if (dimIndex >= arrayType.dimensions.size()) {
            auto var = std::make_unique<VariableExpr>();
            var->name = arrayName;
            var->location = loc;
            var->type = std::make_shared<TypeRef>(arrayType);

            auto idxExpr = std::make_unique<IndexExpr>();
            idxExpr->location = loc;
            idxExpr->name = arrayName;
            idxExpr->object = std::move(var);
            idxExpr->type = arrayType.elementType;

            for (int64_t idx : currentIndices) {
                auto lit = std::make_unique<IntLiteralExpr>();
                lit->location = loc;
                lit->value = idx;
                lit->numericValue = idx;
                idxExpr->indices.push_back(std::move(lit));
            }

            auto assign = std::make_unique<AssignStmt>();
            assign->location = loc;
            assign->lvalue = std::move(idxExpr);
            assign->rvalue = std::move(expr);
            assignments.push_back(std::move(assign));
            return;
        }

        auto *initList = dynamic_cast<InitializerListExpr *>(expr.get());
        if (!initList) {
            sink.Error("Expected initializer list for array dimension", loc);
            return;
        }

        int64_t lower = arrayType.dimensions[dimIndex].lower;
        int64_t upper = arrayType.dimensions[dimIndex].upper;

        for (std::size_t i = 0; i < initList->elements.size(); ++i) {
            int64_t currentIndex = lower + i;
            if (currentIndex > upper) {
                sink.Error("Too many elements in initializer list for array", loc);
                break;
            }

            std::vector<int64_t> nextIndices = currentIndices;
            nextIndices.push_back(currentIndex);

            if (initList->elements[i]) {
                GenerateArrayInitAssignments(std::move(initList->elements[i]), arrayName, arrayType, nextIndices, assignments, loc);
            }
        }
    }

    inline void SemanticAnalyzer::AnalyzeDim(DimStmt &dim) {
        for (DimDecl &decl : dim.decls) {
            if (!ValidateUserIdentifier(decl.name, dim.location)) {
                continue;
            }

            // Member-array REDIM (e.g. `REDIM item(0).Values(0 To 3)`): analyze the object
            // expression and validate bounds, but do not create a new symbol.
            if (decl.memberObject) {
                std::string baseStr = GetBaseIdentifier(*decl.memberObject);
                Symbol *baseSym = symbols.Lookup(baseStr);
                bool isUserType = false;
                if (baseSym && baseSym->type) {
                    std::shared_ptr<TypeRef> bType = baseSym->type;
                    if (bType->IsArray() && bType->elementType)
                        bType = bType->elementType;
                    if (bType->IsUserType())
                        isUserType = true;
                }
                if (!isUserType) {
                    // Not a User Type member access! It must be a dotted array.
                    decl.name = ExpressionName(*decl.memberObject) + "." + decl.name;
                    decl.memberObject = nullptr;
                    // Fall through to standard array logic.
                } else {
                    AnalyzeExpr(*decl.memberObject);
                    for (DimDecl::DimSpec &spec : decl.dimensions) {
                        if (spec.lower.has_value() && spec.lower.value()) {
                            AnalyzeExpr(*spec.lower.value());
                        }
                        if (spec.upper) {
                            AnalyzeExpr(*spec.upper);
                        }
                    }
                    continue;
                }
            }

            if ((decl.type.kind == TypeRef::Kind::FixedString || decl.type.kind == TypeRef::Kind::Bit || decl.type.kind == TypeRef::Kind::UnsignedBit) &&
                decl.type.fixedLength == 0 && !decl.type.fixedLengthName.empty()) {
                int64_t resolvedLength = 0;
                if (ResolveFixedLength(decl.type, dim.location, resolvedLength)) {
                    decl.type.fixedLength = static_cast<uint32_t>(resolvedLength);
                    decl.type.fixedLengthName.clear();
                }
            }

            if ((decl.type.kind == TypeRef::Kind::FixedString || decl.type.kind == TypeRef::Kind::Bit || decl.type.kind == TypeRef::Kind::UnsignedBit) &&
                decl.type.fixedLength == 0) {
                sink.Error("Type length must be greater than zero", dim.location);
            }

            ResolveTypeRef(decl.type);

            std::shared_ptr<TypeRef> type;
            if (decl.type.kind == TypeRef::Kind::Unknown) {
                type = ResolveDefaultType(decl.name);
            } else if (decl.type.kind == TypeRef::Kind::UserType) {
                if (types.FindUserType(decl.type.userTypeName)) {
                    type = types.Intern(decl.type);
                } else {
                    sink.Error("Unknown type '" + decl.type.userTypeName + "'", dim.location);
                    type = BuiltinType::Single();
                }
            } else if (decl.type.kind == TypeRef::Kind::Any) {
                sink.Error("Variable '" + decl.name + "' cannot have type 'ANY'", dim.location);
                type = BuiltinType::Single();
            } else {
                type = types.Intern(decl.type);
            }

            if (!decl.dimensions.empty()) {
                std::vector<TypeRef::Dimension> dims;
                dims.reserve(decl.dimensions.size());
                bool allBoundsKnown = true;
                bool hasUnspecifiedBounds = false;
                for (DimDecl::DimSpec &spec : decl.dimensions) {
                    int64_t lower = optionBase;
                    int64_t upper = 0;
                    bool lowerKnown = false;
                    bool upperKnown = false;

                    auto tryEvalConstInt = [this](const Expr *e, int64_t &out) -> bool {
                        if (!e) {
                            return false;
                        }
                        ConstValue value;
                        if (!EvalConstExpr(*e, value) || value.isString || value.isFloat) {
                            return false;
                        }
                        out = value.isUnsigned ? static_cast<int64_t>(value.uintValue) : value.intValue;
                        return true;
                    };

                    if (spec.unspecified) {
                        hasUnspecifiedBounds = true;
                        allBoundsKnown = false;
                        lower = optionBase;
                        upper = static_cast<int64_t>(optionBase) - 1LL;
                        dims.push_back(TypeRef::Dimension{lower, upper});
                        continue;
                    }

                    if (spec.lower.has_value() && spec.lower.value()) {
                        AnalyzeExpr(*spec.lower.value());
                        lowerKnown = tryEvalConstInt(spec.lower.value().get(), lower);
                    } else {
                        // Implicit lower bound: use optionBase
                        lower = optionBase;
                        lowerKnown = true; // defaults to optionBase which is known
                    }
                    if (spec.upper) {
                        AnalyzeExpr(*spec.upper);
                        upperKnown = tryEvalConstInt(spec.upper.get(), upper);
                    } else {
                        hasUnspecifiedBounds = true;
                    }

                    if (lowerKnown && upperKnown && upper < lower) {
                        sink.Error("Invalid array bounds: lower bound (" + std::to_string(lower) + ") exceeds upper bound (" + std::to_string(upper) + ")",
                                   spec.upper ? spec.upper->location : dim.location);
                    }

                    allBoundsKnown = allBoundsKnown && lowerKnown && upperKnown;
                    dims.push_back(TypeRef::Dimension{lower, upper});
                }
                if (decl.forceFixedArray && decl.forceDynamicArray) {
                    sink.Error("Array cannot be both _STATIC and _DYNAMIC", dim.location);
                }
                if (decl.forceFixedArray && hasUnspecifiedBounds) {
                    sink.Error("_STATIC arrays must specify explicit bounds", dim.location);
                }
                const bool defaultDynamic = ArraysDynamicAt(dim.location);
                const bool wantsStatic =
                    decl.isStatic || decl.forceFixedArray || (!decl.forceDynamicArray && !hasUnspecifiedBounds && allBoundsKnown && !defaultDynamic);
                const bool forceDynamic = !wantsStatic && redimTargets.find(QBX::String::ToUpper(decl.name)) != redimTargets.end();
                const bool arrayDynamic =
                    decl.forceDynamicArray || forceDynamic || dim.isRedim || hasUnspecifiedBounds || !allBoundsKnown || (!wantsStatic && defaultDynamic);
                type = types.MakeArray(type, std::move(dims), arrayDynamic);
            }
            decl.resolvedType = type;

            if (dim.isRedim) {
                Symbol *existing = LookupArray(decl.name);
                if (!existing) {
                    if (!type || !type->IsArray()) {
                        sink.Error("REDIM target must be an array", dim.location);
                        continue;
                    }
                    Symbol symbol(SymbolKind::Array, decl.name, type, dim.location);
                    symbol.isStatic = false;
                    symbol.isDynamic = true;
                    symbol.isShared = decl.isShared;
                    if (!symbols.Declare(std::move(symbol))) {
                        sink.Error("Duplicate variable declaration: " + decl.name, dim.location);
                    }
                    continue;
                }

                if (existing->kind != SymbolKind::Array) {
                    sink.Error("REDIM target '" + decl.name + "' must be an array", dim.location);
                } else if (!type || !type->IsArray()) {
                    sink.Error("REDIM target '" + decl.name + "' must be an array", dim.location);
                } else if (existing->isConst) {
                    sink.Error("REDIM is not allowed for const array '" + decl.name + "'", dim.location);
                } else {
                    if (existing->isStatic) {
                        sink.Error("REDIM is not allowed for static array '" + decl.name + "'", dim.location);
                        continue;
                    }
                    bool preserveCompatible = true;
                    if (dim.isPreserve && existing->type && existing->type->IsArray()) {
                        const std::vector<TypeRef::Dimension> &oldDims = existing->type->dimensions;
                        const std::vector<TypeRef::Dimension> &newDims = type->dimensions;
                        if (!oldDims.empty() && oldDims.size() != newDims.size()) {
                            if (dim.isRetain) {
                                sink.Error("Cannot change the number of elements in array '" + decl.name + "'", dim.location);
                            } else {
                                sink.Error("REDIM _PRESERVE cannot change number of dimensions for '" + decl.name + "'", dim.location);
                            }
                            preserveCompatible = false;
                        } else if (!oldDims.empty() && !dim.isRetain) {
                            // _PRESERVE: only upper bound of last dimension can change.
                            // _RETAIN: any dimension bounds can change — skip these checks.
                            const std::size_t last = oldDims.size() - 1;
                            for (std::size_t i = 0; i < oldDims.size(); ++i) {
                                if (i < last) {
                                    if (oldDims[i].lower != newDims[i].lower || oldDims[i].upper != newDims[i].upper) {
                                        sink.Error("REDIM _PRESERVE can only change upper bound of last dimension for '" + decl.name + "'", dim.location);
                                        preserveCompatible = false;
                                        break;
                                    }
                                } else {
                                    // QB64-PE allows lower bound to change for the last dimension
                                    // when using _PRESERVE: elements are mapped by relative position.
                                }
                            }
                        }
                    }

                    if (!preserveCompatible) {
                        continue;
                    }
                    existing->type = type;
                    existing->isDynamic = true;
                }
            } else {
                Symbol symbol(decl.dimensions.empty() ? SymbolKind::Variable : SymbolKind::Array, decl.name, type, dim.location);
                symbol.isStatic = decl.isStatic;
                if (symbol.kind == SymbolKind::Array) {
                    const bool dynamicArray = type && type->IsArray() && type->dynamicArray;
                    symbol.isDynamic = dynamicArray;
                    symbol.isStatic = !dynamicArray;
                }
                symbol.isShared = decl.isShared;
                if (!symbols.Declare(symbol)) {
                    Symbol *existing = symbols.CurrentScope()->LookupLocal(symbol.name, symbol.kind);
                    if (!existing || existing->kind != SymbolKind::Array) {
                        sink.Error("Duplicate definition of " + decl.name, dim.location);
                    }
                }
            }

            if (decl.initializer.has_value() && decl.initializer.value()) {
                AnalyzeExpr(*decl.initializer.value());

                if (auto *initList = dynamic_cast<InitializerListExpr *>(decl.initializer.value().get())) {
                    if (!type || (!type->IsArray() && type->kind != TypeRef::Kind::UserType)) {
                        sink.Error("Initializer list applied to scalar '" + decl.name + "'", dim.location);
                    } else {
                        initList->type = type; // The list represents the array or UDT
                        if (type->IsArray()) {
                            GenerateArrayInitAssignments(std::move(decl.initializer.value()), decl.name, *type, {}, dim.inlineAssignments, dim.location);
                            decl.initializer.reset();
                        }
                    }
                } else {
                    if (type && type->IsArray()) {
                        sink.Error("Scalar initializer applied to array '" + decl.name + "'", dim.location);
                    } else {
                        if (!decl.initializer.value()->type) {
                            decl.initializer.value()->type = type;
                        }
                        if (!type || !decl.initializer.value()->type || !types.IsConvertible(*decl.initializer.value()->type, *type)) {
                            std::string targetType = type ? type->TypeName() : "unknown";
                            std::string initType = decl.initializer.value()->type ? decl.initializer.value()->type->TypeName() : "unknown";
                            sink.Error("Type mismatch in DIM initializer for '" + decl.name + "': expected " + targetType + ", got " + initType, dim.location);
                        }
                    }
                }
            }
        }
    }

    inline void SemanticAnalyzer::AnalyzeConst(ConstStmt &cst) {
        if (!ValidateUserIdentifier(cst.name, cst.location)) {
            return;
        }

        if (!cst.value) {
            sink.Error("CONST requires a value", cst.location);
            return;
        }

        AnalyzeExpr(*cst.value);

        ConstValue evaluated;
        if (!EvalConstExpr(*cst.value, evaluated)) {
            sink.Error("Value for CONST '" + cst.name + "' must be a compile-time constant", cst.location);
            return;
        }

        std::shared_ptr<TypeRef> type = cst.value->type ? cst.value->type : BuiltinType::Single();

        auto hasExplicitTypeSuffix = [](std::string_view name) { return HasTypeSuffix(name); };

        auto isStringMismatch = [](const ConstValue &value, const TypeRef &targetType) { return targetType.IsString() != value.isString; };

        if (cst.declaredType.has_value()) {
            if (!IsPrimitiveConstType(cst.declaredType.value())) {
                sink.Error("CONST AS type '" + cst.declaredType.value().TypeName() + "' must be a primitive type", cst.location);
                return;
            }
            type = types.Intern(cst.declaredType.value());
            if (isStringMismatch(evaluated, *type)) {
                std::string initType = cst.value->type ? cst.value->type->TypeName() : "unknown";
                sink.Error("Type mismatch in CONST initializer for '" + cst.name + "': expected " + type->TypeName() + ", got " + initType, cst.location);
                return;
            }
            evaluated = CastConstValue(evaluated, *type);
        } else if (hasExplicitTypeSuffix(cst.name)) {
            type = ResolveDefaultType(cst.name);
            if (isStringMismatch(evaluated, *type)) {
                std::string initType = cst.value->type ? cst.value->type->TypeName() : "unknown";
                sink.Error("Type mismatch in CONST initializer for '" + cst.name + "': expected " + type->TypeName() + ", got " + initType, cst.location);
                return;
            }
            evaluated = CastConstValue(evaluated, *type);
        } else {
            // When LHS has no explicit type and no type suffix:
            // Consult _DEFINE and DEF* rules, but widen as needed so the constant
            // holds the evaluated value without precision loss or truncation.
            if (evaluated.isString) {
                type = BuiltinType::String();
            } else if (evaluated.isFloat) {
                std::shared_ptr<TypeRef> defType = ResolveDefaultType(cst.name);
                if (defType && (defType->kind == TypeRef::Kind::Double || defType->kind == TypeRef::Kind::Float)) {
                    type = defType;
                } else if (cst.value->type && cst.value->type->IsFloatingPoint()) {
                    type = cst.value->type;
                } else {
                    type = BuiltinType::Single();
                }
            } else if (evaluated.isUnsigned) {
                std::shared_ptr<TypeRef> defType = ResolveDefaultType(cst.name);
                if (defType && defType->IsUnsigned()) {
                    type = defType;
                } else if (cst.value->type && cst.value->type->IsUnsigned()) {
                    type = cst.value->type;
                } else if (defType && defType->IsInteger()) {
                    type = defType;
                } else if (evaluated.uintValue <= 255ULL) {
                    type = BuiltinType::UnsignedByte();
                } else if (evaluated.uintValue <= 65535ULL) {
                    type = BuiltinType::UnsignedInt();
                } else if (evaluated.uintValue <= 4294967295ULL) {
                    type = BuiltinType::UnsignedLong();
                } else {
                    type = BuiltinType::UnsignedInt64();
                }

                // Widen unsigned type if value does not fit
                if (type->kind == TypeRef::Kind::UnsignedByte && evaluated.uintValue > 255ULL) {
                    type = BuiltinType::UnsignedInt();
                }
                if (type->kind == TypeRef::Kind::UnsignedInteger && evaluated.uintValue > 65535ULL) {
                    type = BuiltinType::UnsignedLong();
                }
                if (type->kind == TypeRef::Kind::UnsignedLong && evaluated.uintValue > 4294967295ULL) {
                    type = BuiltinType::UnsignedInt64();
                }
                if (type->kind == TypeRef::Kind::Byte && evaluated.uintValue > 127ULL) {
                    type = BuiltinType::Integer();
                }
                if (type->kind == TypeRef::Kind::Integer && evaluated.uintValue > 32767ULL) {
                    type = BuiltinType::Long();
                }
                if (type->kind == TypeRef::Kind::Long && evaluated.uintValue > 2147483647ULL) {
                    type = BuiltinType::Integer64();
                }
            } else {
                // Signed integer:
                std::shared_ptr<TypeRef> defType = ResolveDefaultType(cst.name);
                if (defType && (defType->kind == TypeRef::Kind::Double || defType->kind == TypeRef::Kind::Float)) {
                    // DEFDBL or _DEFINE ... AS _FLOAT consulted: represents integer value as double/float with full precision
                    type = defType;
                } else if (defType && defType->IsInteger()) {
                    type = defType;
                } else if (cst.value->type && cst.value->type->IsInteger()) {
                    type = cst.value->type;
                } else {
                    type = BuiltinType::Integer();
                }

                // Promote/widen type if the evaluated constant value does not fit in the candidate type
                constexpr int64_t int16Min = std::numeric_limits<int16_t>::min();
                constexpr int64_t int16Max = std::numeric_limits<int16_t>::max();
                constexpr int64_t int32Min = std::numeric_limits<int32_t>::min();
                constexpr int64_t int32Max = std::numeric_limits<int32_t>::max();

                if (type->kind == TypeRef::Kind::Byte) {
                    if (evaluated.intValue < -128 || evaluated.intValue > 127) {
                        type = BuiltinType::Integer();
                    }
                }
                if (type->kind == TypeRef::Kind::Integer) {
                    if (evaluated.intValue < int16Min || evaluated.intValue > int16Max) {
                        type = BuiltinType::Long();
                    }
                }
                if (type->kind == TypeRef::Kind::Long) {
                    if (evaluated.intValue < int32Min || evaluated.intValue > int32Max) {
                        type = BuiltinType::Integer64();
                    }
                }
                if (type->kind == TypeRef::Kind::UnsignedByte) {
                    if (evaluated.intValue < 0 || evaluated.intValue > 255) {
                        type = (evaluated.intValue < 0) ? BuiltinType::Integer() : BuiltinType::UnsignedInt();
                    }
                }
                if (type->kind == TypeRef::Kind::UnsignedInteger) {
                    if (evaluated.intValue < 0 || evaluated.intValue > 65535) {
                        type = (evaluated.intValue < 0) ? BuiltinType::Long() : BuiltinType::UnsignedLong();
                    }
                }
                if (type->kind == TypeRef::Kind::UnsignedLong) {
                    if (evaluated.intValue < 0 || evaluated.intValue > 4294967295LL) {
                        type = (evaluated.intValue < 0) ? BuiltinType::Integer64() : BuiltinType::UnsignedInt64();
                    }
                }
                if (type->kind == TypeRef::Kind::Integer) {
                    if (evaluated.intValue < int16Min || evaluated.intValue > int16Max) {
                        type = BuiltinType::Long();
                    }
                }
                if (type->kind == TypeRef::Kind::Long) {
                    if (evaluated.intValue < int32Min || evaluated.intValue > int32Max) {
                        type = BuiltinType::Integer64();
                    }
                }
            }
            evaluated = CastConstValue(evaluated, *type);
        }

        Symbol symbol(SymbolKind::Constant, cst.name, type, cst.location);
        StoreConstSymbolValue(symbol, evaluated);
        if (!symbols.Declare(std::move(symbol))) {
            sink.Error("Duplicate constant " + cst.name, cst.location);
        }
    }

    inline void SemanticAnalyzer::AnalyzeDefType(DefTypeStmt &def) {
        std::shared_ptr<TypeRef> type = BuiltinType::Single();
        switch (def.typeKind) {
        case TypeRef::Kind::Integer:
            type = BuiltinType::Integer();
            break;
        case TypeRef::Kind::Long:
            type = BuiltinType::Long();
            break;
        case TypeRef::Kind::Single:
            type = BuiltinType::Single();
            break;
        case TypeRef::Kind::Double:
            type = BuiltinType::Double();
            break;
        case TypeRef::Kind::String:
            type = BuiltinType::String();
            break;
        default:
            type = BuiltinType::Single();
            break;
        }
        for (auto [first, last] : def.ranges) {
            defaults.SetRange(first, last, type);
        }
    }

    inline void SemanticAnalyzer::AnalyzeDefine(DefineStmt &def) {
        ResolveTypeRef(def.type);
        if (def.type.kind == TypeRef::Kind::Unknown) {
            sink.Error("_DEFINE requires a valid data type", def.location);
            return;
        }
        if (def.type.kind == TypeRef::Kind::UserType) {
            sink.Error("_DEFINE does not support user-defined types", def.location);
            return;
        }
        std::shared_ptr<TypeRef> type = types.Intern(def.type);
        for (auto [first, last] : def.ranges) {
            defaults.SetRange(first, last, type);
        }
    }

    inline void SemanticAnalyzer::AnalyzeDraw(DrawStmt &draw) {
        if (draw.command) {
            AnalyzeExpr(*draw.command);
            if (!draw.command->type || !draw.command->type->IsString()) {
                sink.Error("DRAW requires a string expression", draw.command->location);
            }
        }
    }

    inline void SemanticAnalyzer::AnalyzePrint(PrintStmt &print) {
        if (print.fileNum.has_value() && print.fileNum.value()) {
            AnalyzeExpr(*print.fileNum.value());
        }

        if (print.isUsing && print.usingFmt.has_value() && print.usingFmt.value()) {
            AnalyzeExpr(*print.usingFmt.value());
        }

        for (PrintItem &item : print.items) {
            if (item.expr) {
                AnalyzeExpr(*item.expr);
            }
        }
    }

    inline void SemanticAnalyzer::AnalyzeOut(OutStmt &out) {
        if (out.port) {
            AnalyzeExpr(*out.port);
            if (out.port->type && !out.port->type->IsNumeric() && out.port->type->kind != TypeRef::Kind::Offset &&
                out.port->type->kind != TypeRef::Kind::UnsignedOffset) {
                sink.Error("Type mismatch: port in OUT statement must be numeric", out.port->location);
            }
        }
        if (out.data) {
            AnalyzeExpr(*out.data);
            if (out.data->type && !out.data->type->IsNumeric() && out.data->type->kind != TypeRef::Kind::Offset &&
                out.data->type->kind != TypeRef::Kind::UnsignedOffset) {
                sink.Error("Type mismatch: data in OUT statement must be numeric", out.data->location);
            }
        }
    }

    inline void SemanticAnalyzer::AnalyzeRun(RunStmt &run) {
        if (run.lineNumber.has_value()) {
            if (!labelContexts.empty()) {
                std::string canonical = CanonicalLabel(run.lineNumber.value());
                if (!canonical.empty()) {
                    labelContexts.front().referenced.emplace_back(canonical, run.location);
                }
            }
        }
        if (run.filespec) {
            AnalyzeExpr(*run.filespec);
            if (run.filespec->type && run.filespec->type->kind != TypeRef::Kind::String) {
                sink.Error("Type mismatch: expected STRING for program file name in RUN", run.filespec->location);
            }
        }
        if (run.commandParams) {
            AnalyzeExpr(*run.commandParams);
            if (run.commandParams->type && run.commandParams->type->kind != TypeRef::Kind::String) {
                sink.Error("Type mismatch: expected STRING for command parameters in RUN", run.commandParams->location);
            }
        }
    }

    inline void SemanticAnalyzer::AnalyzeChain(ChainStmt &chain) {
        if (chain.moduleName) {
            AnalyzeExpr(*chain.moduleName);
            if (chain.moduleName->type && chain.moduleName->type->kind != TypeRef::Kind::String) {
                sink.Error("Type mismatch: expected STRING for module name in CHAIN", chain.moduleName->location);
            }
        }
        if (chain.commandParams) {
            AnalyzeExpr(*chain.commandParams);
            if (chain.commandParams->type && chain.commandParams->type->kind != TypeRef::Kind::String) {
                sink.Error("Type mismatch: expected STRING for command parameters in CHAIN", chain.commandParams->location);
            }
        }
    }

    inline void SemanticAnalyzer::AnalyzeInput(InputStmt &input) {
        if (input.fileNum.has_value() && input.fileNum.value()) {
            AnalyzeExpr(*input.fileNum.value());
        }
        if (input.prompt.has_value() && input.prompt.value()) {
            AnalyzeExpr(*input.prompt.value());
        }
        for (ExprPtr &target : input.targets) {
            if (target) {
                AnalyzeExpr(*target);
                if (!CheckLvalue(*target)) {
                    std::string targetName = ExpressionName(*target);
                    if (targetName.empty()) {
                        sink.Error("INPUT target must be an assignable variable", target->location);
                    } else {
                        sink.Error("INPUT target '" + targetName + "' must be an assignable variable", target->location);
                    }
                }
            }
        }
    }

    inline bool SemanticAnalyzer::IsConstExpression(const Expr &expr) const {
        if (expr.parenthesized) {
            return false;
        }

        if (auto *var = dynamic_cast<const VariableExpr *>(&expr)) {
            const Symbol *symbol = symbols.Lookup(var->name);
            return symbol && symbol->isConst;
        }

        if (auto *idx = dynamic_cast<const IndexExpr *>(&expr)) {
            if (idx->object) {
                return IsConstExpression(*idx->object);
            }
            Symbol *symbol = symbols.Lookup(idx->name);
            return symbol && symbol->isConst;
        }

        if (auto *mem = dynamic_cast<const MemberExpr *>(&expr)) {
            if (auto *baseVar = dynamic_cast<const VariableExpr *>(mem->object.get())) {
                std::string baseUpper = QBX::String::ToUpper(baseVar->name);
                if (types.FindEnum(baseUpper)) {
                    return true;
                }
            }
            if (mem->object) {
                return IsConstExpression(*mem->object);
            }
            return false;
        }

        if (auto *call = dynamic_cast<const CallExpr *>(&expr)) {
            const Symbol *symbol = LookupArray(call->name);
            if (symbol) {
                return symbol->isConst;
            }
        }

        return false;
    }

    inline bool SemanticAnalyzer::CheckLvalue(const Expr &expr) {
        // A parenthesized expression is a value, not a modifiable lvalue.
        if (expr.parenthesized) {
            return false;
        }

        if (IsConstExpression(expr)) {
            return false;
        }

        if (auto *var = dynamic_cast<const VariableExpr *>(&expr)) {
            if (var->builtinId == BuiltinId::Clipboard || var->builtinId == BuiltinId::ClipboardImage) {
                return true;
            }
            if (var->builtinId != BuiltinId::None) {
                return false;
            }
            if (symbols.Lookup(var->name, SymbolKind::Variable)) {
                return true;
            }
            if (Symbol *symbol = symbols.Lookup(var->name)) {
                if (symbol->kind == SymbolKind::Constant) {
                    return false;
                }
                if (symbol->kind == SymbolKind::Function) {
                    return inFunction && QBX::String::ToUpper(currentRoutineName) == QBX::String::ToUpper(var->name);
                }
                return true;
            }
            return true;
        }

        if (dynamic_cast<const IndexExpr *>(&expr) || dynamic_cast<const MemberExpr *>(&expr)) {
            return true;
        }

        if (auto *call = dynamic_cast<const CallExpr *>(&expr)) {
            if (call->builtinId == BuiltinId::Mid || call->builtinId == BuiltinId::Asc) {
                if (!call->args.empty() && call->args[0] && IsConstExpression(*call->args[0])) {
                    return false;
                }
                return true;
            }
            // _IIF always returns a value, never an lvalue - even if argument types have BYREF
            if (call->builtinId == BuiltinId::Iif) {
                return false;
            }
            if (LookupArray(call->name)) {
                return true;
            }
            if (Symbol *symbol = symbols.LookupSubOrFunction(call->name)) {
                return symbol->kind == SymbolKind::Function && symbol->returnByRef;
            }
        }
        return false;
    }

    // Check if an expression is valid as a BYREF argument.
    // Non-string BYREF parameters accept lvalues, arithmetic expressions, literals,
    // and value-returning function calls; the C++ backend emits a temporary variable
    // when the expression is not a direct lvalue.
    // STRING BYREF parameters accept any string expression because the compiler emits a temporary DString.
    // CONST variables/expressions are allowed for non-const BYREF scalars: the backend creates a
    // temporary copy. CONST arrays cannot bind to non-const BYREF array parameters because a
    // deep copy would be required.
    inline bool SemanticAnalyzer::IsByRefArgumentValid(const Expr &expr, const ParamSpec &param, bool isSubCall) {
        (void)isSubCall;
        const TypeRef paramType = param.type ? *param.type : TypeRef{};

        // A const array may not bind to a non-const BYREF array parameter (it would require
        // a deep copy). For scalars, CONST actuals are allowed: the backend emits a temporary
        // copy so the original cannot be modified.
        if (!param.byVal && !param.isConst && IsConstExpression(expr) && paramType.IsArray()) {
            return false;
        }

        if (paramType.IsString()) {
            return expr.type && expr.type->IsString();
        }

        if (dynamic_cast<const VariableExpr *>(&expr)) {
            return true;
        }

        if (dynamic_cast<const IndexExpr *>(&expr) || dynamic_cast<const MemberExpr *>(&expr)) {
            return true;
        }

        if (auto *call = dynamic_cast<const CallExpr *>(&expr)) {
            // _IIF returns a value; like any other value it binds to BYREF through a
            // temporary (QB64-PE behaviour).
            // Array element access via () is a valid lvalue
            if (LookupArray(call->name)) {
                return true;
            }
            // Functions returning BYREF are valid
            if (Symbol *symbol = symbols.LookupSubOrFunction(call->name)) {
                if (symbol->kind == SymbolKind::Function && symbol->returnByRef) {
                    return true;
                }
            }
            // Value-returning function calls and SUB-call arguments may be passed as
            // temporaries; the C++ backend emits a by-reference temporary when needed.
            return true;
        }

        // Arithmetic and unary expressions are allowed as temporaries in any call context.
        if (dynamic_cast<const BinaryExpr *>(&expr) || dynamic_cast<const UnaryExpr *>(&expr)) {
            return true;
        }

        // Numeric literals and simple arithmetic expressions can be passed to BYREF
        // parameters; the C++ backend emits a temporary variable for non-lvalues.
        if (dynamic_cast<const IntLiteralExpr *>(&expr) || dynamic_cast<const FloatLiteralExpr *>(&expr)) {
            return true;
        }

        if (paramType.kind == TypeRef::Kind::Any && dynamic_cast<const StringLiteralExpr *>(&expr)) {
            return true;
        }

        return false;
    }

    inline bool SemanticAnalyzer::IsByRefLvalue(const Expr &expr) const {
        if (auto *var = dynamic_cast<const VariableExpr *>(&expr)) {
            if (symbols.Lookup(var->name, SymbolKind::Constant)) {
                return false;
            }
            if (Symbol *sym = symbols.Lookup(var->name)) {
                if (sym->kind == SymbolKind::Function) {
                    if (!inFunction || QBX::String::ToUpper(currentRoutineName) != QBX::String::ToUpper(var->name)) {
                        return false;
                    }
                }
            }
            return true;
        }

        if (dynamic_cast<const IndexExpr *>(&expr) || dynamic_cast<const MemberExpr *>(&expr)) {
            return true;
        }

        if (auto *call = dynamic_cast<const CallExpr *>(&expr)) {
            if (call->builtinId == BuiltinId::Iif) {
                return false;
            }
            if (LookupArray(call->name)) {
                return true;
            }
            if (Symbol *symbol = symbols.LookupSubOrFunction(call->name)) {
                return symbol->kind == SymbolKind::Function && symbol->returnByRef;
            }
        }

        return false;
    }

    inline bool SemanticAnalyzer::TypesMatchForByRef(const TypeRef &paramType, const TypeRef &argType) const {
        // AS ANY is a wildcard for BYREF parameter/argument compatibility.
        if (paramType.kind == TypeRef::Kind::Any || argType.kind == TypeRef::Kind::Any) {
            return true;
        }
        if (paramType.IsArray() && argType.IsArray()) {
            return QBX::String::TrimCopy(paramType.CppTypeName()) == QBX::String::TrimCopy(argType.CppTypeName());
        }
        if (paramType.IsString() && argType.IsString()) {
            if (paramType.kind == TypeRef::Kind::FixedString || argType.kind == TypeRef::Kind::FixedString) {
                return QBX::String::TrimCopy(paramType.CppTypeName()) == QBX::String::TrimCopy(argType.CppTypeName());
            }
            return paramType.kind == argType.kind;
        }
        if (paramType.IsString() || argType.IsString()) {
            return false;
        }
        return QBX::String::TrimCopy(paramType.CppTypeName()) == QBX::String::TrimCopy(argType.CppTypeName());
    }

    inline bool SemanticAnalyzer::ProcedureParamTypesMatch(const TypeRef &a, const TypeRef &b) const {
        // AS ANY is a wildcard that matches any concrete parameter/return type.
        if (a.kind == TypeRef::Kind::Any || b.kind == TypeRef::Kind::Any) {
            return true;
        }
        if (a.kind != b.kind) {
            return false;
        }
        if (a.kind == TypeRef::Kind::Array) {
            if (!a.elementType || !b.elementType) {
                return false;
            }
            return ProcedureParamTypesMatch(*a.elementType, *b.elementType);
        }
        if (a.kind == TypeRef::Kind::UserType) {
            return QBX::String::ToUpper(a.userTypeName) == QBX::String::ToUpper(b.userTypeName);
        }
        if (a.kind == TypeRef::Kind::FixedString || a.kind == TypeRef::Kind::Bit || a.kind == TypeRef::Kind::UnsignedBit) {
            return a.fixedLength == b.fixedLength;
        }
        return true;
    }

    inline bool SemanticAnalyzer::ProcedureReturnTypesMatch(const TypeRef &a, const TypeRef &b) const {
        return ProcedureParamTypesMatch(a, b);
    }

    inline std::string SemanticAnalyzer::ParamTypeDescription(const ParamSpec &param) const {
        if (!param.type) {
            return "UNKNOWN";
        }
        if (param.isArray) {
            if (param.arrayDimensions > 0) {
                return "ARRAY" + std::string(param.arrayDimensions, ',') + " of " +
                       ParamTypeDescription({"", param.type->elementType ? param.type->elementType : param.type, false, false, false, false, false, 0});
            }
            const TypeRef *elem = LeafElementType(*param.type);
            if (elem) {
                return "ARRAY() of " + ParamTypeDescription({"", std::make_shared<TypeRef>(*elem), false, false, false, false, false, 0});
            }
        }
        if (param.type->kind == TypeRef::Kind::Any) {
            return "ANY";
        }
        return param.type->TypeName();
    }

    inline bool SemanticAnalyzer::DefaultValuesMatch(const std::shared_ptr<Expr> &a, const std::shared_ptr<Expr> &b, const TypeRef &paramType) {
        if (!a || !b) {
            return a == b;
        }
        if (a == b) {
            return true;
        }
        ConstValue aValue;
        ConstValue bValue;
        bool aIsConst = EvalConstExpr(*a, aValue);
        bool bIsConst = EvalConstExpr(*b, bValue);
        if (aIsConst && bIsConst) {
            aValue = CastConstValue(aValue, paramType);
            bValue = CastConstValue(bValue, paramType);
            if (aValue.isString != bValue.isString) {
                return false;
            }
            if (aValue.isString) {
                return aValue.stringValue == bValue.stringValue;
            }
            if (aValue.isFloat || bValue.isFloat) {
                long double av = aValue.isFloat ? aValue.floatValue : static_cast<long double>(aValue.isUnsigned ? aValue.uintValue : aValue.intValue);
                long double bv = bValue.isFloat ? bValue.floatValue : static_cast<long double>(bValue.isUnsigned ? bValue.uintValue : bValue.intValue);
                return av == bv;
            }
            if (aValue.isUnsigned || bValue.isUnsigned) {
                return aValue.uintValue == bValue.uintValue;
            }
            return aValue.intValue == bValue.intValue;
        }
        // If both default values are non-constant, we cannot verify equality at compile time.
        if (!aIsConst && !bIsConst) {
            return true;
        }
        return false;
    }

    inline bool SemanticAnalyzer::MergeProcedureParams(const std::string &kind, const std::string &name, std::vector<ParamSpec> &base,
                                                       const std::vector<ParamSpec> &other, const SourceLocation &loc) {
        if (base.size() != other.size()) {
            sink.Error(kind + " '" + name + "' has " + std::to_string(base.size()) + " parameter(s) but another declaration/definition has " +
                           std::to_string(other.size()),
                       loc);
            return false;
        }

        for (std::size_t i = 0; i < base.size(); ++i) {
            ParamSpec &dst = base[i];
            const ParamSpec &src = other[i];

            // Parameter mode and array shape must agree exactly.
            if (dst.isArray != src.isArray) {
                sink.Error("Parameter " + std::to_string(i + 1) + " of " + kind + " '" + name + "' is " + (dst.isArray ? "an array" : "a scalar") +
                               " in one declaration and " + (src.isArray ? "an array" : "a scalar") + " in the other",
                           loc);
                return false;
            }
            if (dst.byVal != src.byVal) {
                sink.Error("Parameter " + std::to_string(i + 1) + " of " + kind + " '" + name + "' is passed BYVAL in one declaration and BYREF in the other",
                           loc);
                return false;
            }
            if (dst.isConst != src.isConst) {
                sink.Error("Parameter " + std::to_string(i + 1) + " of " + kind + " '" + name + "' is CONST in one declaration and non-CONST in the other",
                           loc);
                return false;
            }
            if (dst.isArray && dst.arrayDimensions != 0 && src.arrayDimensions != 0 && dst.arrayDimensions != src.arrayDimensions) {
                sink.Error(
                    "Array parameter " + std::to_string(i + 1) + " of " + kind + " '" + name + "' has different number of dimensions in two declarations", loc);
                return false;
            }
            if (dst.isArray && dst.arrayDimensions == 0) {
                dst.arrayDimensions = src.arrayDimensions;
            }

            if (!dst.type || !src.type) {
                sink.Error("Parameter " + std::to_string(i + 1) + " of " + kind + " '" + name + "' has an unresolved type", loc);
                return false;
            }
            if (!ProcedureParamTypesMatch(*dst.type, *src.type)) {
                sink.Error("Parameter " + std::to_string(i + 1) + " of " + kind + " '" + name + "' has type '" + ParamTypeDescription(dst) +
                               "' in one place and type '" + ParamTypeDescription(src) + "' in another",
                           loc);
                return false;
            }

            const TypeRef *dstLeaf = dst.type ? LeafElementType(*dst.type) : nullptr;
            const TypeRef *srcLeaf = src.type ? LeafElementType(*src.type) : nullptr;
            if (dstLeaf && dstLeaf->kind == TypeRef::Kind::Any && srcLeaf && srcLeaf->kind != TypeRef::Kind::Any) {
                dst.type = src.type;
            }

            // Collect default values from both sides.  If both provide a default,
            // they must be the same (or both non-constant, which we cannot verify).
            if (dst.hasDefault && src.hasDefault) {
                if (!DefaultValuesMatch(dst.defaultValue, src.defaultValue, *dst.type)) {
                    sink.Error("Default value for parameter " + std::to_string(i + 1) + " of " + kind + " '" + name + "' does not match", loc);
                    return false;
                }
            } else if (src.hasDefault) {
                dst.hasDefault = true;
                dst.defaultParenthesized = src.defaultParenthesized;
                dst.defaultValue = src.defaultValue;
            }
            // If only dst has a default, keep it.
        }
        return true;
    }

    inline void SemanticAnalyzer::WarnByRefTemporary(const Expr *arg, const ParamSpec &param, const SourceLocation &loc) {
        if (!showWarnings) {
            return;
        }

        if (!arg || param.byVal || !param.type) {
            return;
        }

        // A parenthesised argument is the QB64-PE idiom for "pass this by value";
        // the user deliberately grouped it, so no warning is needed.
        if (arg->parenthesized) {
            return;
        }

        bool lvalue = IsByRefLvalue(*arg);
        bool typeMatches = false;
        if (lvalue && arg->type) {
            if (param.type->IsArray()) {
                const TypeRef *paramElem = LeafElementType(*param.type);
                const TypeRef *argElem = GetExprArrayElementType(*arg);
                typeMatches = paramElem && argElem && TypesMatchForByRef(*paramElem, *argElem);
            } else {
                typeMatches = TypesMatchForByRef(*param.type, *arg->type);
            }
        }

        // A type-matching lvalue is bound directly with no warning.
        if (lvalue && typeMatches) {
            return;
        }

        if (dynamic_cast<const IntLiteralExpr *>(arg) || dynamic_cast<const FloatLiteralExpr *>(arg) || dynamic_cast<const StringLiteralExpr *>(arg)) {
            sink.Warning("literal passed to BYREF parameter '" + param.name + "' will not affect the caller", loc);
        } else if (dynamic_cast<const BinaryExpr *>(arg) || dynamic_cast<const UnaryExpr *>(arg) || dynamic_cast<const CastExpr *>(arg)) {
            sink.Warning("expression passed to BYREF parameter '" + param.name + "' will not affect the caller", loc);
        } else if (dynamic_cast<const CallExpr *>(arg)) {
            sink.Warning("function result passed to BYREF parameter '" + param.name + "' will not affect the caller", loc);
        } else if (lvalue && arg->type && !TypesMatchForByRef(*param.type, *arg->type)) {
            sink.Warning("type mismatch for BYREF parameter '" + param.name + "'; a temporary copy will be used", loc);
        } else {
            sink.Warning("argument to BYREF parameter '" + param.name + "' will be passed by value", loc);
        }
    }

    inline const TypeRef *SemanticAnalyzer::LeafElementType(const TypeRef &type) const {
        const TypeRef *current = &type;
        while (current && current->IsArray() && current->elementType) {
            current = current->elementType.get();
        }
        return current;
    }

    inline const TypeRef *SemanticAnalyzer::GetExprArrayType(const Expr &expr) const {
        if (expr.type && expr.type->IsArray()) {
            return expr.type.get();
        }
        if (auto *var = dynamic_cast<const VariableExpr *>(&expr)) {
            const Symbol *sym = LookupArray(var->name);
            if (sym && sym->type && sym->type->IsArray()) {
                return sym->type.get();
            }
        } else if (auto *call = dynamic_cast<const CallExpr *>(&expr)) {
            if (call->args.empty()) {
                const Symbol *sym = LookupArray(call->name);
                if (sym && sym->type && sym->type->IsArray()) {
                    return sym->type.get();
                }
            }
        } else if (auto *idx = dynamic_cast<const IndexExpr *>(&expr)) {
            if (idx->type && idx->type->IsArray()) {
                return idx->type.get();
            }
        } else if (auto *mem = dynamic_cast<const MemberExpr *>(&expr)) {
            if (mem->type && mem->type->IsArray()) {
                return mem->type.get();
            }
        }
        return nullptr;
    }

    inline const TypeRef *SemanticAnalyzer::GetExprArrayElementType(const Expr &expr) const {
        const TypeRef *arrayType = GetExprArrayType(expr);
        return arrayType ? LeafElementType(*arrayType) : nullptr;
    }

    inline int32_t SemanticAnalyzer::GetExprArrayDimensionCount(const Expr &expr) const {
        const TypeRef *arrayType = GetExprArrayType(expr);
        if (arrayType && arrayType->IsArray() && !arrayType->dimensions.empty()) {
            return static_cast<int32_t>(arrayType->dimensions.size());
        }
        return -1;
    }

    inline bool SemanticAnalyzer::GetCurrentRoutineArrayParamDependency(const Expr &arg, OpenArrayParamKey &out) const {
        std::string name;
        if (auto *callArg = dynamic_cast<const CallExpr *>(&arg)) {
            if (callArg->args.empty()) {
                name = callArg->name;
            }
        } else if (auto *varArg = dynamic_cast<const VariableExpr *>(&arg)) {
            name = varArg->name;
        }
        if (!name.empty()) {
            std::string upper = QBX::String::ToUpper(name);
            if (activeRoutineArrayParams.find(upper) != activeRoutineArrayParams.end()) {
                out = {currentRoutineName, upper};
                return true;
            }
        }
        return false;
    }

    inline void SemanticAnalyzer::RecordOpenArrayArgument(const OpenArrayParamKey &target, int32_t concreteCount, const SourceLocation &loc) {
        openArrayParamObservations[target].push_back({concreteCount, {}, false, loc});
    }

    inline void SemanticAnalyzer::RecordOpenArrayArgument(const OpenArrayParamKey &target, const OpenArrayParamKey &dependency, const SourceLocation &loc) {
        openArrayParamObservations[target].push_back({-1, dependency, true, loc});
    }

    inline void SemanticAnalyzer::RecordArrayParamUsage(const OpenArrayParamKey &target, int32_t dimensions, const SourceLocation &loc) {
        // If this is the current routine's parameter and it has explicit dimensions, check immediately.
        auto it = activeRoutineArrayParams.find(target.param);
        if (it != activeRoutineArrayParams.end() && it->second->arrayDimensions > 0) {
            if (dimensions != it->second->arrayDimensions) {
                sink.Error("Incorrect number of dimensions for array parameter '" + it->second->name + "': expected " +
                               std::to_string(it->second->arrayDimensions) + ", got " + std::to_string(dimensions),
                           loc);
            }
            return;
        }
        openArrayParamObservations[target].push_back({dimensions, {}, false, loc});
    }

    inline bool SemanticAnalyzer::ValidateArrayArgument(const Expr &arg, ParamSpec &param, const std::string &routineName, bool isExternal,
                                                        const SourceLocation &loc) {
        if (!param.type) {
            sink.Error("Array parameter '" + param.name + "' has no type", loc);
            return false;
        }
        const TypeRef *argElem = GetExprArrayElementType(arg);
        const TypeRef *paramElem = LeafElementType(*param.type);
        if (!argElem || !paramElem) {
            sink.Error("Argument for array parameter '" + param.name + "' must be an array", loc);
            return false;
        }
        if (!TypesMatchForByRef(*paramElem, *argElem)) {
            std::string expected = paramElem->TypeName();
            std::string got = argElem->TypeName();
            sink.Error("Type mismatch for array parameter '" + param.name + "': expected " + expected + ", got " + got, loc);
            return false;
        }

        OpenArrayParamKey target{routineName, QBX::String::ToUpper(param.name)};
        OpenArrayParamKey dep;
        bool hasDep = GetCurrentRoutineArrayParamDependency(arg, dep);
        ParamSpec *depSpec = nullptr;
        if (hasDep) {
            auto it = activeRoutineArrayParams.find(dep.param);
            if (it != activeRoutineArrayParams.end()) {
                depSpec = it->second;
            }
        }

        int32_t argDims = -1;
        if (depSpec && depSpec->arrayDimensions > 0) {
            argDims = depSpec->arrayDimensions;
        } else {
            argDims = GetExprArrayDimensionCount(arg);
        }

        if (param.arrayDimensions > 0) {
            if (argDims >= 0 && argDims != param.arrayDimensions) {
                sink.Error("Dimension mismatch for array parameter '" + param.name + "': expected " + std::to_string(param.arrayDimensions) +
                               " dimensions, got " + std::to_string(argDims),
                           loc);
                return false;
            }
            if (hasDep && dep != target && depSpec && depSpec->arrayDimensions == 0) {
                // An open parameter is being passed where a fixed number of dimensions is
                // required, so constrain the open parameter to that count.
                RecordOpenArrayArgument(dep, param.arrayDimensions, loc);
            }
        } else if (param.arrayDimensions == 0) {
            if (hasDep && dep != target && depSpec && depSpec->arrayDimensions == 0) {
                RecordOpenArrayArgument(target, dep, loc);
            } else {
                int32_t concrete = -1;
                if (depSpec && depSpec->arrayDimensions > 0) {
                    concrete = depSpec->arrayDimensions;
                } else if (argDims >= 0) {
                    concrete = argDims;
                }
                if (concrete >= 0) {
                    RecordOpenArrayArgument(target, concrete, loc);
                }
            }
        }

        if (isExternal) {
            bool validExternalElement = paramElem->IsNumeric() || paramElem->kind == TypeRef::Kind::FixedString;
            if (paramElem->kind == TypeRef::Kind::UserType && !types.ContainsArrayOrDynamicString(*paramElem)) {
                validExternalElement = true;
            }
            if (!validExternalElement) {
                sink.Error("External array parameter '" + param.name + "' element type must be numeric, fixed STRING, or a UDT without arrays/dynamic strings",
                           loc);
                return false;
            }
            const TypeRef *argType = GetExprArrayType(arg);
            if (argType && argType->IsFixedArray()) {
                for (const TypeRef::Dimension &dim : argType->dimensions) {
                    if (dim.lower != 0) {
                        sink.Error("Fixed array passed to external parameter '" + param.name + "' must have lower bound 0 in all dimensions", loc);
                        return false;
                    }
                }
            }
        }
        return true;
    }

    inline void SemanticAnalyzer::ResolveOpenArrayParameters() {
        if (openArrayParamObservations.empty()) {
            return;
        }

        // Build a map from open-array parameter key to the final ParamSpec/ParamDecl.
        std::unordered_map<OpenArrayParamKey, ParamSpec *, OpenArrayParamKeyHash> finalSpecMap;
        for (const Symbol *csym : symbols.RootScope()->AllSymbols()) {
            if (csym->kind != SymbolKind::Sub && csym->kind != SymbolKind::Function) {
                continue;
            }
            Symbol *sym = const_cast<Symbol *>(csym);
            for (std::size_t i = 0; i < sym->params.size(); ++i) {
                ParamSpec &ps = sym->params[i];
                if (ps.isArray) {
                    finalSpecMap[{sym->name, QBX::String::ToUpper(ps.name)}] = &ps;
                }
            }
        }

        std::unordered_map<OpenArrayParamKey, int32_t, OpenArrayParamKeyHash> resolved;
        bool changed = true;
        while (changed) {
            changed = false;
            for (auto &kv : openArrayParamObservations) {
                const OpenArrayParamKey &param = kv.first;
                int32_t current = resolved.count(param) ? resolved[param] : -1;
                if (current == -2) {
                    continue;
                }

                int32_t candidate = -1;
                bool conflict = false;
                for (const auto &obs : kv.second) {
                    int32_t count = obs.concreteCount;
                    if (obs.hasDependency) {
                        auto it = resolved.find(obs.dependency);
                        if (it != resolved.end() && it->second >= 0) {
                            count = it->second;
                        } else {
                            count = -1;
                        }
                    }
                    if (count < 0) {
                        continue;
                    }
                    if (candidate < 0) {
                        candidate = count;
                    } else if (count != candidate) {
                        conflict = true;
                    }
                }

                if (conflict) {
                    if (current != -2) {
                        resolved[param] = -2;
                        changed = true;
                        sink.Error("Array parameter '" + param.param + "' used with inconsistent dimensions", kv.second.front().loc);
                    }
                } else if (candidate >= 0 && current != candidate) {
                    resolved[param] = candidate;
                    changed = true;
                }
            }
        }

        for (auto &kv : resolved) {
            const OpenArrayParamKey &param = kv.first;
            int32_t count = kv.second;
            if (count < 0) {
                continue;
            }

            auto specIt = finalSpecMap.find(param);
            if (specIt == finalSpecMap.end() || !specIt->second || !specIt->second->type) {
                continue;
            }
            ParamSpec *ps = specIt->second;

            ps->arrayDimensions = count;

            TypeRef newType = *ps->type;
            newType.dimensions.clear();
            for (int32_t i = 0; i < count; ++i) {
                newType.dimensions.push_back(TypeRef::Dimension{0, -1});
            }
            ps->type = types.Intern(newType);

            auto declIt = openArrayParamDeclMap.find(param);
            if (declIt != openArrayParamDeclMap.end()) {
                declIt->second->arrayDimensions = count;
                declIt->second->type = newType;
            }
        }
    }

    inline void SemanticAnalyzer::ValidateProcedureDeclarations() {
        for (const Symbol *csym : symbols.RootScope()->AllSymbols()) {
            if (csym->kind != SymbolKind::Sub && csym->kind != SymbolKind::Function) {
                continue;
            }
            if (csym->isExternal) {
                continue;
            }
            // Concrete definitions already get ValidateParamType errors during analysis;
            // only check forward declarations (no body in this TU) for unrefined ANY.
            if (csym->hasBody) {
                continue;
            }
            for (const ParamSpec &param : csym->params) {
                const TypeRef *leaf = param.type ? LeafElementType(*param.type) : nullptr;
                if (leaf && leaf->kind == TypeRef::Kind::Any) {
                    // BYVAL ANY already gets its own diagnostic from ValidateParamType;
                    // skip it here to avoid a duplicate error for the same issue.
                    if (param.byVal) {
                        continue;
                    }
                    sink.Error("Parameter '" + param.name + "' of '" + csym->name +
                                   "' is declared AS ANY but was never called with a User-Defined Type (UDT) argument "
                                   "in this translation unit; AS ANY is only permitted for UDT parameters in BASIC procedure declarations",
                               csym->declaredAt);
                    break;
                }
            }
        }
    }

    inline void SemanticAnalyzer::AnalyzeAssign(AssignStmt &assign) {
        if (assign.lvalue) {
            AnalyzeExpr(*assign.lvalue);
            if (!CheckLvalue(*assign.lvalue)) {
                std::string targetName = assign.lvalue ? ExpressionName(*assign.lvalue) : std::string{};
                if (targetName.empty()) {
                    sink.Error("Expected assignable expression", assign.location);
                } else {
                    sink.Error("'" + targetName + "' is not an assignable expression", assign.location);
                }
            }
        }
        if (assign.rvalue) {
            AnalyzeExpr(*assign.rvalue);

            // If the RHS is an initializer list, type it as the LHS type and recursively check elements
            if (auto *initList = dynamic_cast<InitializerListExpr *>(assign.rvalue.get())) {
                if (assign.lvalue && assign.lvalue->type) {
                    if (!assign.lvalue->type->IsArray() && assign.lvalue->type->kind != TypeRef::Kind::UserType) {
                        sink.Error("Initializer list assigned to scalar", assign.location);
                    } else {
                        initList->type = assign.lvalue->type;
                        if (initList->type->IsArray()) {
                            std::shared_ptr<TypeRef> elementType = initList->type->elementType;
                            for (auto &elem : initList->elements) {
                                if (elem && elem->type) {
                                    if (!types.IsConvertible(*elem->type, *elementType)) {
                                        sink.Error("Type mismatch in assignment initializer list", assign.location);
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
        if (assign.lvalue && assign.rvalue && assign.lvalue->type && assign.rvalue->type) {
            if (!dynamic_cast<const InitializerListExpr *>(assign.rvalue.get()) && assign.lvalue->type->kind != TypeRef::Kind::Unknown &&
                assign.rvalue->type->kind != TypeRef::Kind::Unknown) {
                if (!types.IsConvertible(*assign.rvalue->type, *assign.lvalue->type)) {
                    sink.Error("Type mismatch in assignment: expected " + assign.lvalue->type->TypeName() + ", got " + assign.rvalue->type->TypeName(),
                               assign.location);
                } else {
                    assign.rvalue = Coerce(std::move(assign.rvalue), assign.lvalue->type, assign.location);
                }
            }
        }
    }

    inline void SemanticAnalyzer::AnalyzeSwap(SwapStmt &sw) {
        if (sw.a) {
            AnalyzeExpr(*sw.a);
        }
        if (sw.b) {
            AnalyzeExpr(*sw.b);
        }
        if (!sw.a || !sw.b) {
            return;
        }
        if (!CheckLvalue(*sw.a) || !CheckLvalue(*sw.b)) {
            std::string aName = sw.a ? ExpressionName(*sw.a) : std::string{};
            std::string bName = sw.b ? ExpressionName(*sw.b) : std::string{};
            if (aName.empty() || bName.empty()) {
                sink.Error("SWAP requires assignable expressions", sw.location);
            } else {
                sink.Error("SWAP operands '" + aName + "' and '" + bName + "' must be assignable expressions", sw.location);
            }
            return;
        }
        if (sw.a->type && sw.b->type && sw.a->type->kind != sw.b->type->kind) {
            if (!types.IsConvertible(*sw.a->type, *sw.b->type) || !types.IsConvertible(*sw.b->type, *sw.a->type)) {
                std::string aName = sw.a ? ExpressionName(*sw.a) : std::string{};
                std::string bName = sw.b ? ExpressionName(*sw.b) : std::string{};
                std::string aType = sw.a->type ? sw.a->type->TypeName() : std::string{"unknown"};
                std::string bType = sw.b->type ? sw.b->type->TypeName() : std::string{"unknown"};
                if (aName.empty() || bName.empty()) {
                    sink.Error("Type mismatch in SWAP (" + aType + " vs " + bType + ")", sw.location);
                } else {
                    sink.Error("Type mismatch in SWAP between '" + aName + "' (" + aType + ") and '" + bName + "' (" + bType + ")", sw.location);
                }
            }
        }
    }

    inline void SemanticAnalyzer::AnalyzeCallStmt(CallStmt &call) {
        Symbol *symbol = symbols.LookupSubOrFunction(call.name, true);
        if (symbol) {
            symbol->isReferenced = true;
        }

        if (symbol && symbol->kind == SymbolKind::Function && !call.isExplicitCall) {
            sink.Error("FUNCTION '" + call.name + "' cannot be called as a statement without using its return value; use CALL to discard it", call.location);
            return;
        }

        if (call.builtinId != BuiltinId::None && !call.isExplicitCall) {
            if (Builtins::Get().Lookup(call.builtinId) && !Builtins::Get().IsStatementBuiltin(call.builtinId)) {
                sink.Error("FUNCTION '" + call.name + "' cannot be called as a statement without using its return value; use CALL to discard it",
                           call.location);
                return;
            }
        }

        if (call.builtinId == BuiltinId::Clear) {
            if (inSub || inFunction) {
                sink.Error("CLEAR cannot be used inside a SUB/FUNCTION", call.location);
            }
        }
        if (call.builtinId == BuiltinId::Font) {
            for (size_t i = 0; i < call.args.size(); ++i) {
                ExprPtr &arg = call.args[i];
                if (arg) {
                    AnalyzeExpr(*arg);
                    if (arg->type && arg->type->IsString()) {
                        sink.Error("Type mismatch in '_FONT' argument " + std::to_string(i + 1) + ": expected numeric handle, got " + arg->type->TypeName(),
                                   arg->location);
                    }
                }
            }
            return;
        }
        if (call.builtinId == BuiltinId::Wave) {
            for (ExprPtr &arg : call.args) {
                if (arg) {
                    AnalyzeExpr(*arg);
                }
            }
            if (!call.args.empty() && call.args[0] && call.args[0]->type && !call.args[0]->type->IsNumeric()) {
                sink.Error("Type mismatch in '_WAVE' voice argument: expected numeric, got " + call.args[0]->type->TypeName(), call.args[0]->location);
            }
            if (call.args.size() >= 2 && call.args[1]) {
                const Expr &waveArg = *call.args[1];
                const TypeRef *elemType = GetExprArrayElementType(waveArg);
                if (!elemType) {
                    if (auto *waveCall = dynamic_cast<const CallExpr *>(&waveArg)) {
                        if (const Symbol *arrSym = LookupArray(waveCall->name); arrSym && arrSym->type && arrSym->type->IsArray()) {
                            elemType = LeafElementType(*arrSym->type);
                        }
                    } else if (auto *waveIdx = dynamic_cast<const IndexExpr *>(&waveArg);
                               waveIdx && waveIdx->object && waveIdx->object->type && waveIdx->object->type->IsArray()) {
                        elemType = LeafElementType(*waveIdx->object->type);
                    }
                }
                if (!elemType) {
                    sink.Error("Argument 2 in '_WAVE' must be a numeric array or indexed array element", call.args[1]->location);
                } else if (!elemType->IsNumeric()) {
                    sink.Error("Type mismatch in '_WAVE' waveform array: expected numeric elements, got " + elemType->TypeName(), call.args[1]->location);
                }
            }
            if (call.args.size() >= 3 && call.args[2] && call.args[2]->type && !call.args[2]->type->IsNumeric()) {
                sink.Error("Type mismatch in '_WAVE' frame count: expected numeric, got " + call.args[2]->type->TypeName(), call.args[2]->location);
            }
            return;
        }

        for (size_t i = 0; i < call.args.size(); ++i) {
            ExprPtr &arg = call.args[i];
            if (arg) {
                AnalyzeExpr(*arg);
            }

            if (!symbol || i >= symbol->params.size() || !arg) {
                continue;
            }

            ParamSpec &param = symbol->params[i];
            const TypeRef *paramLeaf = param.type ? LeafElementType(*param.type) : nullptr;
            if (!symbol->isExternal && paramLeaf && paramLeaf->kind == TypeRef::Kind::Any && arg && arg->type) {
                if (param.isArray) {
                    const TypeRef *argArrayType = GetExprArrayType(*arg);
                    const TypeRef *argElemType = GetExprArrayElementType(*arg);
                    if (!argArrayType || !argElemType) {
                        sink.Error("Argument for array parameter '" + param.name + "' must be an array", arg->location);
                        continue;
                    }
                    if (argElemType->kind == TypeRef::Kind::UserType) {
                        symbol->params[i].type = types.Intern(*argArrayType);
                        if (symbol->params[i].arrayDimensions <= 0) {
                            symbol->params[i].arrayDimensions = GetExprArrayDimensionCount(*arg);
                        }
                    } else {
                        sink.Error("Parameter '" + param.name +
                                       "' declared AS ANY can only accept a User-Defined Type (UDT) argument; "
                                       "using a primitive type with AS ANY is not permitted in BASIC procedure declarations",
                                   arg->location);
                        continue;
                    }
                } else {
                    if (GetExprArrayType(*arg) != nullptr) {
                        sink.Error("Cannot pass array to scalar parameter '" + param.name + "'", arg->location);
                        continue;
                    }
                    if (arg->type->kind == TypeRef::Kind::UserType) {
                        symbol->params[i].type = arg->type;
                    } else {
                        sink.Error("Parameter '" + param.name +
                                       "' declared AS ANY can only accept a User-Defined Type (UDT) argument; "
                                       "using a primitive type with AS ANY is not permitted in BASIC procedure declarations",
                                   arg->location);
                        continue;
                    }
                }
            }
            if (param.isArray && arg) {
                if (!ValidateArrayArgument(*arg, param, symbol->name, symbol->isExternal, arg->location)) {
                    continue;
                }
            }
            // QBX64: BYREF parameters accept literals/expressions by creating temporaries,
            // matching QB64-PE. Reject only values that cannot be turned into a temp.
            if (!param.byVal && arg) {
                if (!IsByRefArgumentValid(*arg, param, true)) {
                    if (auto *innerCall = dynamic_cast<const CallExpr *>(arg.get()); innerCall && innerCall->builtinId == BuiltinId::Iif) {
                        sink.Error("BYREF argument must be assignable expression", arg->location);
                    } else {
                        sink.Error("BYREF parameter '" + param.name + "' requires an assignable argument", arg->location);
                    }
                } else if (!param.isConst) {
                    WarnByRefTemporary(arg.get(), param, arg->location);
                }
            }
        }

        if (call.builtinId != BuiltinId::None) {
            int32_t minArgs = Builtins::Get().MinArgs(call.builtinId);
            int32_t maxArgs = Builtins::Get().MaxArgs(call.builtinId);
            if (static_cast<int32_t>(call.args.size()) < minArgs) {
                sink.Error("Built-in statement '" + call.name + "' requires at least " + std::to_string(minArgs) + " argument(s)", call.location);
                return;
            }
            if (maxArgs >= 0 && static_cast<int32_t>(call.args.size()) > maxArgs) {
                sink.Error("Built-in statement '" + call.name + "' accepts at most " + std::to_string(maxArgs) + " argument(s)", call.location);
                return;
            }

            if (call.builtinId == BuiltinId::Absolute) {
                if (!call.args.empty() && call.args.back() && call.args.back()->type) {
                    const TypeRef &lastType = *call.args.back()->type;
                    if (!lastType.IsNumeric() && lastType.kind != TypeRef::Kind::Offset && lastType.kind != TypeRef::Kind::UnsignedOffset) {
                        sink.Error("Type mismatch: offset in ABSOLUTE statement must be numeric", call.args.back()->location);
                    }
                }
            }

            if (call.builtinId == BuiltinId::Wait) {
                for (size_t i = 0; i < call.args.size(); ++i) {
                    if (call.args[i] && call.args[i]->type) {
                        const TypeRef &argType = *call.args[i]->type;
                        if (!argType.IsNumeric() && argType.kind != TypeRef::Kind::Offset && argType.kind != TypeRef::Kind::UnsignedOffset) {
                            sink.Error("Type mismatch: argument " + std::to_string(i + 1) + " in WAIT statement must be numeric", call.args[i]->location);
                        }
                    }
                }
            }

            if (call.builtinId == BuiltinId::Seek) {
                if (call.args.size() != 2 || !call.args[0] || !call.args[1]) {
                    sink.Error("SEEK statement requires exactly 2 arguments: file number and position", call.location);
                } else {
                    if (call.args[0]->type && !call.args[0]->type->IsNumeric()) {
                        sink.Error("Type mismatch: file number in SEEK statement must be numeric", call.args[0]->location);
                    }
                    if (call.args[1]->type && !call.args[1]->type->IsNumeric()) {
                        sink.Error("Type mismatch: position in SEEK statement must be numeric", call.args[1]->location);
                    }
                }
            }

            if (call.builtinId == BuiltinId::Ioctl) {
                if (call.args.size() != 2 || !call.args[0] || !call.args[1]) {
                    sink.Error("IOCTL statement requires exactly 2 arguments: file number and command string", call.location);
                } else {
                    if (call.args[0]->type && !call.args[0]->type->IsNumeric() && call.args[0]->type->kind != TypeRef::Kind::Offset &&
                        call.args[0]->type->kind != TypeRef::Kind::UnsignedOffset) {
                        sink.Error("Type mismatch: file number in IOCTL statement must be numeric", call.args[0]->location);
                    }
                    if (call.args[1]->type && !call.args[1]->type->IsString()) {
                        sink.Error("Type mismatch: command in IOCTL statement must be a string", call.args[1]->location);
                    }
                }
            }

            if (call.builtinId == BuiltinId::Signal) {
                if (call.args.empty()) {
                    sink.Error("SIGNAL statement requires at least 1 argument: signal number", call.location);
                } else if (call.args.size() > 2) {
                    sink.Error("SIGNAL statement accepts at most 2 arguments: signal number and process ID", call.location);
                } else {
                    if (call.args[0] && call.args[0]->type && !call.args[0]->type->IsNumeric() && call.args[0]->type->kind != TypeRef::Kind::Offset &&
                        call.args[0]->type->kind != TypeRef::Kind::UnsignedOffset) {
                        sink.Error("Type mismatch: signal number in SIGNAL statement must be numeric", call.args[0]->location);
                    }
                    if (call.args.size() > 1 && call.args[1] && call.args[1]->type && !call.args[1]->type->IsNumeric() &&
                        call.args[1]->type->kind != TypeRef::Kind::Offset && call.args[1]->type->kind != TypeRef::Kind::UnsignedOffset) {
                        sink.Error("Type mismatch: process ID in SIGNAL statement must be numeric", call.args[1]->location);
                    }
                }
            }

            if (call.builtinId == BuiltinId::SetUEvent) {
                if (call.args.size() > 1) {
                    sink.Error("SETUEVENT statement accepts at most 1 argument: channel number", call.location);
                } else if (!call.args.empty()) {
                    if (call.args[0] && call.args[0]->type && !call.args[0]->type->IsNumeric() && call.args[0]->type->kind != TypeRef::Kind::Offset &&
                        call.args[0]->type->kind != TypeRef::Kind::UnsignedOffset) {
                        sink.Error("Type mismatch: channel number in SETUEVENT statement must be numeric", call.args[0]->location);
                    }
                }
            }

            if (call.builtinId == BuiltinId::FilesStmt && !call.args.empty() && call.args[0] && call.args[0]->type && !call.args[0]->type->IsString()) {
                sink.Error("Type mismatch: file specification in FILES statement must be STRING", call.args[0]->location);
            }

            if (call.builtinId == BuiltinId::MemFree) {
                if (call.args.size() != 1 || !call.args[0] || !call.args[0]->type || call.args[0]->type->kind != TypeRef::Kind::Mem) {
                    sink.Error("Type mismatch: _MEMFREE requires a _MEM variable", call.location);
                }
            } else if (call.builtinId == BuiltinId::MemGet || call.builtinId == BuiltinId::MemPut) {
                if (call.args.size() < 3 || !call.args[0] || !call.args[1] || !call.args[2]) {
                    sink.Error("Built-in statement '" + call.name + "' requires 3 arguments", call.location);
                } else {
                    if (call.args[0]->type && call.args[0]->type->kind != TypeRef::Kind::Mem) {
                        sink.Error("Type mismatch: first argument to '" + call.name + "' must be _MEM", call.args[0]->location);
                    }
                    if (call.args[1]->type && !call.args[1]->type->IsNumeric()) {
                        sink.Error("Type mismatch: offset in '" + call.name + "' must be numeric", call.args[1]->location);
                    }
                }
            } else if (call.builtinId == BuiltinId::MemFill) {
                if (call.args.size() < 4 || !call.args[0] || !call.args[1] || !call.args[2] || !call.args[3]) {
                    sink.Error("_MEMFILL requires 4 arguments", call.location);
                } else {
                    if (call.args[0]->type && call.args[0]->type->kind != TypeRef::Kind::Mem) {
                        sink.Error("Type mismatch: first argument to _MEMFILL must be _MEM", call.args[0]->location);
                    }
                    if (call.args[1]->type && !call.args[1]->type->IsNumeric()) {
                        sink.Error("Type mismatch: offset in _MEMFILL must be numeric", call.args[1]->location);
                    }
                    if (call.args[2]->type && !call.args[2]->type->IsNumeric()) {
                        sink.Error("Type mismatch: size in _MEMFILL must be numeric", call.args[2]->location);
                    }
                }
            } else if (call.builtinId == BuiltinId::MemCopy) {
                if (call.args.size() < 5 || !call.args[0] || !call.args[1] || !call.args[2] || !call.args[3] || !call.args[4]) {
                    sink.Error("_MEMCOPY requires 5 arguments", call.location);
                } else {
                    if (call.args[0]->type && call.args[0]->type->kind != TypeRef::Kind::Mem) {
                        sink.Error("Type mismatch: source block in _MEMCOPY must be _MEM", call.args[0]->location);
                    }
                    if (call.args[3]->type && call.args[3]->type->kind != TypeRef::Kind::Mem) {
                        sink.Error("Type mismatch: destination block in _MEMCOPY must be _MEM", call.args[3]->location);
                    }
                }
            }
        }

        if (!symbol) {
            return;
        }

        if (call.args.size() > symbol->params.size()) {
            return;
        }

        for (size_t i = call.args.size(); i < symbol->params.size(); ++i) {
            ParamSpec &param = symbol->params[i];
            if (!param.byVal) {
                if (param.hasDefault) {
                    if (showWarnings && !param.defaultParenthesized && !param.isConst) {
                        sink.Warning("using default value for BYREF parameter '" + param.name + "'; the default is passed by value", call.location);
                    }
                } else {
                    sink.Error("Missing argument '" + param.name + "' for call to '" + call.name + "'", call.location);
                }
                continue;
            }
            if (!param.hasDefault) {
                sink.Error("Missing argument '" + param.name + "' for call to '" + call.name + "'", call.location);
            }
        }
    }

    inline void SemanticAnalyzer::AnalyzeErase(EraseStmt &eraseStmt) {
        for (EraseStmt::Item &item : eraseStmt.arrays) {
            if (item.memberObject) {
                std::string baseStr = GetBaseIdentifier(*item.memberObject);
                Symbol *baseSym = symbols.Lookup(baseStr);
                bool isUserType = false;
                if (baseSym && baseSym->type) {
                    std::shared_ptr<TypeRef> bType = baseSym->type;
                    if (bType->IsArray() && bType->elementType)
                        bType = bType->elementType;
                    if (bType->IsUserType())
                        isUserType = true;
                }
                if (!isUserType) {
                    item.name = ExpressionName(*item.memberObject) + "." + item.member;
                    item.memberObject = nullptr;
                    item.member.clear();
                    // Fall through to standard array logic.
                } else {
                    // Deep member ERASE: analyze the chain expression to populate types.
                    AnalyzeExpr(*item.memberObject);
                    std::string baseName = ExpressionName(*item.memberObject);
                    std::string memberName = baseName.empty() ? item.member : baseName + "." + item.member;
                    if (IsConstExpression(*item.memberObject)) {
                        sink.Error("Cannot ERASE const array '" + memberName + "'", eraseStmt.location);
                    }
                    if (item.memberObject->type) {
                        std::shared_ptr<TypeRef> objectType = item.memberObject->type;
                        if (objectType->IsArray() && objectType->elementType) {
                            objectType = objectType->elementType;
                        }
                        if (objectType->IsUserType()) {
                            std::string resolvedType = ResolveUserType(objectType->userTypeName);
                            const UserTypeInfo *userType = resolvedType.empty() ? nullptr : types.FindUserType(resolvedType);
                            const UserTypeField *field = userType ? userType->FindField(item.member) : nullptr;
                            if (!field || !field->type || !field->type->IsArray()) {
                                sink.Error("Undefined array '" + memberName + "' passed to ERASE", eraseStmt.location);
                            }
                        } else {
                            sink.Error("Undefined array '" + memberName + "' passed to ERASE", eraseStmt.location);
                        }
                    }
                    continue;
                }
            }
            if (item.index) {
                AnalyzeExpr(*item.index);
            }
            if (!item.member.empty()) {
                Symbol *symbol = symbols.Lookup(item.name);
                if (!symbol) {
                    sink.Error("ERASE requires an existing array '" + item.name + "'", eraseStmt.location);
                } else if (symbol->isConst) {
                    sink.Error("Cannot ERASE const array '" + item.name + "'", eraseStmt.location);
                }
                continue;
            }
            const Symbol *symbol = LookupArray(item.name);
            if (!symbol) {
                sink.Error("ERASE requires an existing array '" + item.name + "'", eraseStmt.location);
            } else if (symbol->isConst) {
                sink.Error("Cannot ERASE const array '" + item.name + "'", eraseStmt.location);
            }
        }
    }

    inline void SemanticAnalyzer::AnalyzeLabel(LabelStmt &label) {
        if (!ValidateUserIdentifier(label.label, label.location)) {
            return;
        }
        RegisterLabel(label.label, label.location);
    }

    inline void SemanticAnalyzer::AnalyzeGoto(GotoStmt &gt) {
        RegisterJumpTarget(gt.label, gt.location);
    }

    inline void SemanticAnalyzer::AnalyzeGosub(GosubStmt &gs) {
        RegisterJumpTarget(gs.label, gs.location);
    }

    inline void SemanticAnalyzer::AnalyzeReturn(ReturnStmt &ret) {
        if (ret.label.has_value()) {
            RegisterJumpTarget(ret.label.value(), ret.location);
        }
    }

    inline void SemanticAnalyzer::AnalyzeTimer(TimerStmt &timer) {
        if (timer.id) {
            AnalyzeExpr(*timer.id);
            if (!timer.id->type || !timer.id->type->IsNumeric()) {
                sink.Error("Timer ID must be a numeric value", timer.id->location);
            }
        }
    }

    inline void SemanticAnalyzer::AnalyzeSignal(SignalStmt &stmt) {
        if (stmt.sig) {
            AnalyzeExpr(*stmt.sig);
            if (!stmt.sig->type || !stmt.sig->type->IsNumeric()) {
                sink.Error("SIGNAL number must be a numeric value", stmt.sig->location);
            }
        }
    }

    inline void SemanticAnalyzer::AnalyzeRaiseSignal(RaiseSignalStmt &stmt) {
        if (stmt.sig) {
            AnalyzeExpr(*stmt.sig);
            if (!stmt.sig->type || !stmt.sig->type->IsNumeric()) {
                sink.Error("SIGNAL number must be a numeric value", stmt.sig->location);
            }
        }
        if (stmt.pid) {
            AnalyzeExpr(*stmt.pid);
            if (!stmt.pid->type || !stmt.pid->type->IsNumeric()) {
                sink.Error("SIGNAL process ID must be a numeric value", stmt.pid->location);
            }
        }
    }

    inline void SemanticAnalyzer::AnalyzeUEvent(UEventStmt &stmt) {
        if (stmt.channel) {
            AnalyzeExpr(*stmt.channel);
            if (!stmt.channel->type || !stmt.channel->type->IsNumeric()) {
                sink.Error("UEVENT channel must be a numeric value", stmt.channel->location);
            }
        }
    }

    inline void SemanticAnalyzer::AnalyzeSetUEvent(SetUEventStmt &stmt) {
        if (stmt.channel) {
            AnalyzeExpr(*stmt.channel);
            if (!stmt.channel->type || !stmt.channel->type->IsNumeric()) {
                sink.Error("SETUEVENT channel must be a numeric value", stmt.channel->location);
            }
        }
    }

    inline void SemanticAnalyzer::AnalyzeOnGoto(OnGotoStmt &onGoto) {
        if (onGoto.selector) {
            AnalyzeExpr(*onGoto.selector);
        }
        bool isTimerGosub = false;
        if (onGoto.isGosub && onGoto.selector) {
            if (auto *call = dynamic_cast<const CallExpr *>(onGoto.selector.get())) {
                if (call->builtinId == BuiltinId::Timer) {
                    isTimerGosub = true;
                }
            }
        }
        for (const std::string &target : onGoto.targets) {
            if (isTimerGosub) {
                if (!labelContexts.empty()) {
                    std::string canonical = CanonicalLabel(target);
                    if (!canonical.empty()) {
                        labelContexts.front().referenced.push_back({canonical, onGoto.location});
                    }
                }
            } else {
                RegisterJumpTarget(target, onGoto.location);
            }
        }
    }

    inline void SemanticAnalyzer::AnalyzeOnError(OnErrorStmt &onError) {
        if (onError.isLocal && !inSub && !inFunction) {
            sink.Error("ON LOCAL ERROR is only valid inside a SUB or FUNCTION", onError.location);
        }

        if ((onError.mode == OnErrorStmt::Mode::GotoLabel || onError.mode == OnErrorStmt::Mode::NewHandler) && onError.label.has_value()) {
            if (onError.isLocal || (!inSub && !inFunction)) {
                RegisterJumpTarget(onError.label.value(), onError.location);
                return;
            }

            if (labelContexts.empty()) {
                return;
            }

            std::string canonical = CanonicalLabel(onError.label.value());
            if (canonical.empty()) {
                sink.Error("invalid label target", onError.location);
                return;
            }

            // Plain ON ERROR inside a SUB/FUNCTION still targets the module-level handler model.
            labelContexts.front().referenced.emplace_back(canonical, onError.location);
        }
    }

    inline void SemanticAnalyzer::AnalyzeAssert(AssertStmt &assertStmt) {
        if (assertStmt.condition) {
            AnalyzeExpr(*assertStmt.condition);
            if (!assertStmt.condition->type || !assertStmt.condition->type->IsNumeric()) {
                sink.Error("_ASSERT condition must be a numeric expression", assertStmt.condition->location);
            }
        }

        if (assertStmt.message) {
            AnalyzeExpr(*assertStmt.message);
            if (!assertStmt.message->type || !assertStmt.message->type->IsString()) {
                sink.Error("_ASSERT message must be a string expression", assertStmt.message->location);
            }
        }
    }

    inline void SemanticAnalyzer::AnalyzeField(FieldStmt &stmt) {
        if (stmt.fileNum) {
            AnalyzeExpr(*stmt.fileNum);
            if (stmt.fileNum->type && !stmt.fileNum->type->IsNumeric() && stmt.fileNum->type->kind != TypeRef::Kind::Offset &&
                stmt.fileNum->type->kind != TypeRef::Kind::UnsignedOffset) {
                sink.Error("Type mismatch: file number in FIELD must be numeric", stmt.fileNum->location);
            }
        }
        for (auto &item : stmt.fields) {
            if (item.width) {
                AnalyzeExpr(*item.width);
                if (item.width->type && !item.width->type->IsNumeric()) {
                    sink.Error("Type mismatch: width in FIELD must be numeric", item.width->location);
                }
            }
            if (!item.varName.empty()) {
                Symbol *sym = symbols.Lookup(item.varName);
                if (!sym) {
                    if (requireExplicitVariables) {
                        sink.Error("Variable '" + item.varName + "' must be declared (OPTION _EXPLICIT)", stmt.location);
                    } else {
                        auto vType = ResolveDefaultType(item.varName);
                        Symbol implicit(SymbolKind::Variable, item.varName, vType, stmt.location);
                        symbols.Declare(std::move(implicit));
                        sym = symbols.Lookup(item.varName);
                    }
                }
                if (sym && sym->type && !sym->type->IsString()) {
                    sink.Error("Type mismatch: FIELD variable '" + item.varName + "' must be STRING", stmt.location);
                }
            }
        }
    }

    inline void SemanticAnalyzer::AnalyzeLSet(LSetStmt &stmt) {
        if (stmt.target) {
            AnalyzeExpr(*stmt.target);
            if (stmt.target->type && !stmt.target->type->IsString()) {
                sink.Error("Type mismatch: target variable in " + std::string(stmt.isRset ? "RSET" : "LSET") + " must be STRING", stmt.target->location);
            }
        }
        if (stmt.value) {
            AnalyzeExpr(*stmt.value);
            if (stmt.value->type && !stmt.value->type->IsString()) {
                sink.Error("Type mismatch: value in " + std::string(stmt.isRset ? "RSET" : "LSET") + " must be STRING", stmt.value->location);
            }
        }
    }

    inline void SemanticAnalyzer::AnalyzeMidStmt(MidStmt &stmt) {
        if (stmt.target) {
            AnalyzeExpr(*stmt.target);
            if (!CheckLvalue(*stmt.target)) {
                std::string targetName = ExpressionName(*stmt.target);
                if (targetName.empty()) {
                    sink.Error("Expected assignable expression in MID$ statement", stmt.location);
                } else {
                    sink.Error("'" + targetName + "' is not an assignable expression in MID$ statement", stmt.location);
                }
            } else if (stmt.target->type && !stmt.target->type->IsString()) {
                sink.Error("Type mismatch: expected STRING in MID$ statement", stmt.target->location);
            }
        }
        if (stmt.start) {
            AnalyzeExpr(*stmt.start);
            if (stmt.start->type && !stmt.start->type->IsNumeric()) {
                sink.Error("Type mismatch: start position in MID$ statement must be numeric", stmt.start->location);
            }
        }
        if (stmt.length) {
            AnalyzeExpr(*stmt.length);
            if (stmt.length->type && !stmt.length->type->IsNumeric()) {
                sink.Error("Type mismatch: length in MID$ statement must be numeric", stmt.length->location);
            }
        }
        if (stmt.value) {
            AnalyzeExpr(*stmt.value);
            if (stmt.value->type && !stmt.value->type->IsString()) {
                sink.Error("Type mismatch: replacement value in MID$ statement must be STRING", stmt.value->location);
            }
        }
    }

    inline void SemanticAnalyzer::AnalyzeAscStmt(AscStmt &stmt) {
        if (stmt.target) {
            AnalyzeExpr(*stmt.target);
            if (!CheckLvalue(*stmt.target)) {
                std::string targetName = ExpressionName(*stmt.target);
                if (targetName.empty()) {
                    sink.Error("Expected assignable expression in ASC statement", stmt.location);
                } else {
                    sink.Error("'" + targetName + "' is not an assignable expression in ASC statement", stmt.location);
                }
            } else if (stmt.target->type && !stmt.target->type->IsString()) {
                sink.Error("Type mismatch: expected STRING in ASC statement", stmt.target->location);
            }
        }
        if (stmt.position) {
            AnalyzeExpr(*stmt.position);
            if (stmt.position->type && !stmt.position->type->IsNumeric()) {
                sink.Error("Type mismatch: position in ASC statement must be numeric", stmt.position->location);
            }
        }
        if (stmt.value) {
            AnalyzeExpr(*stmt.value);
            if (stmt.value->type && !stmt.value->type->IsNumeric()) {
                sink.Error("Type mismatch: replacement code in ASC statement must be numeric", stmt.value->location);
            }
        }
    }

    inline void SemanticAnalyzer::AnalyzeSubDef(SubDefStmt &sub) {
        if (!IsAtModuleLevel()) {
            sink.Error("SUB must be defined at module level", sub.location);
            return;
        }

        if (QBX::String::ToUpper(sub.name) == Keyword::K__GL) {
            if (!sub.params.empty()) {
                sink.Error("SUB _GL cannot accept parameters", sub.location);
                return;
            }
        } else {
            ValidateUserIdentifier(sub.name, sub.location);
        }

        std::string prevRoutineKey = currentRoutineKey;
        ++routineDepth;
        currentRoutineKey = SubRoutineKey(sub.name);

        std::vector<ParamSpec> builtParams;
        builtParams.reserve(sub.params.size());
        for (ParamDecl &param : sub.params) {
            ValidateUserIdentifier(param.name, sub.location);
            if (param.type.kind == TypeRef::Kind::Unknown) {
                param.type = *ResolveDefaultType(param.name);
            }
            ResolveTypeRef(param.type);
            std::shared_ptr<TypeRef> pType = types.Intern(param.type);
            if (param.isArray && !pType->IsArray()) {
                pType = types.MakeArray(pType, {}, true);
                param.type = *pType;
            }
            ValidateParamType(param, sub.location, false, false);
            builtParams.emplace_back(param.name, pType, param.isArray, param.byVal, param.isConst, static_cast<bool>(param.defaultValue),
                                     param.defaultValue && param.defaultValue->parenthesized, param.arrayDimensions, param.defaultValue);
        }

        Symbol *existing = symbols.RootScope()->LookupLocal(sub.name, SymbolKind::Sub);
        if (!existing) {
            std::shared_ptr<TypeRef> subType = nullptr;
            Symbol subSymbol(SymbolKind::Sub, sub.name, subType, sub.location);
            subSymbol.params = std::move(builtParams);
            symbols.RootScope()->Declare(std::move(subSymbol));
            existing = symbols.RootScope()->LookupLocal(sub.name, SymbolKind::Sub);
        } else {
            if (existing->hasBody) {
                sink.Error("Duplicate definition of SUB " + sub.name, sub.location);
                return;
            }
            if (existing->isExternal) {
                sink.Error("External declaration of SUB '" + sub.name + "' conflicts with its definition", sub.location);
                return;
            }
            if (!existing->isPrototype && !MergeProcedureParams("SUB", sub.name, builtParams, existing->params, sub.location)) {
                return;
            }
            existing->params = std::move(builtParams);
            existing->isPrototype = false;
            existing->isExternal = false;
            existing->libName.clear();
            existing->aliasName.clear();
            existing->isCdecl = false;
            existing->isStaticLib = false;
            existing->isDynamicLib = false;
            existing->isCustomTypeLib = false;
            existing->isLibraryBlock = false;
        }

        // Create a new scope for the SUB body
        symbols.PushScope(sub.name);
        inSub = true;
        BeginLabelContext(sub.name);

        for (ParamDecl &param : sub.params) {
            if (param.type.kind == TypeRef::Kind::Unknown) {
                param.type = *ResolveDefaultType(param.name);
            }
            ResolveTypeRef(param.type);
            std::shared_ptr<TypeRef> pType = types.Intern(param.type);
            if (param.isArray && !pType->IsArray()) {
                pType = types.MakeArray(pType, {}, true);
                param.type = *pType;
            }
            if (showWarnings && !param.byVal && !param.isConst && param.defaultValue && !param.defaultValue->parenthesized) {
                sink.Warning("BYREF parameter '" + param.name + "' has a default value; omitted arguments will use a temporary copy", sub.location);
            }
            if (param.defaultValue) {
                AnalyzeExpr(*param.defaultValue);
            }
            Symbol paramSymbol(pType->IsArray() ? SymbolKind::Array : SymbolKind::Variable, param.name, pType, sub.location);
            paramSymbol.isDynamic = pType->dynamicArray;
            paramSymbol.isStatic = !pType->dynamicArray;
            paramSymbol.isConst = param.isConst;
            symbols.Declare(std::move(paramSymbol));
        }

        currentRoutineName = QBX::String::ToUpper(sub.name);

        activeRoutineArrayParams.clear();
        if (existing) {
            for (std::size_t i = 0; i < existing->params.size() && i < sub.params.size(); ++i) {
                ParamSpec &ps = existing->params[i];
                if (ps.isArray) {
                    activeRoutineArrayParams[QBX::String::ToUpper(ps.name)] = &ps;
                    openArrayParamDeclMap[{currentRoutineName, QBX::String::ToUpper(ps.name)}] = &sub.params[i];
                }
            }
        }

        if (sub.body) {
            AnalyzeStmt(*sub.body);
        }
        activeRoutineArrayParams.clear();
        currentRoutineName.clear();

        if (existing) {
            existing->hasBody = true;
        }
        EndLabelContext();
        inSub = false;
        --routineDepth;
        currentRoutineKey = std::move(prevRoutineKey);
        symbols.PopScope();
    }

    inline void SemanticAnalyzer::AnalyzeFunctionDef(FunctionDefStmt &fn) {
        if (!IsAtModuleLevel()) {
            const char *msg = fn.isDefFn ? "DEF FN must be defined at module level" : "FUNCTION must be defined at module level";
            sink.Error(msg, fn.location);
            return;
        }

        ValidateUserIdentifier(fn.name, fn.location);

        for (ParamDecl &param : fn.params) {
            ValidateUserIdentifier(param.name, fn.location);
        }

        std::string prevRoutineKey = currentRoutineKey;
        ++routineDepth;
        if (fn.returnType.kind == TypeRef::Kind::Unknown) {
            fn.returnType = *ResolveDefaultType(fn.name);
        }
        currentRoutineKey = FunctionRoutineKey(fn.name, fn.returnType);

        std::string fnNameUpper = QBX::String::ToUpper(fn.name);

        if (fn.isDefFn) {
            if (fnNameUpper.size() < 2 || fnNameUpper.substr(0, 2) != Keyword::K_FN) {
                sink.Error("DEF FN function name must begin with 'FN'", fn.location);
            }
            if (fn.returnType.kind == TypeRef::Kind::Unknown) {
                fn.returnType = *ResolveDefaultType(fn.name);
            }
            for (ParamDecl &param : fn.params) {
                if (param.type.kind == TypeRef::Kind::Unknown) {
                    param.type = *ResolveDefaultType(param.name);
                }
            }
        }

        ResolveTypeRef(fn.returnType);
        for (ParamDecl &param : fn.params) {
            ResolveTypeRef(param.type);
        }

        // DEF FN scalar parameters are passed BYVAL unless an explicit mode is given.
        // Arrays must remain BYREF to match QB semantics and the generated ArrayView binding.
        for (ParamDecl &param : fn.params) {
            if (fn.isDefFn && !param.byRef && !param.byVal && !param.isArray) {
                param.byVal = true;
            }
        }

        std::vector<ParamSpec> builtParams;
        builtParams.reserve(fn.params.size());
        for (ParamDecl &param : fn.params) {
            if (param.type.kind == TypeRef::Kind::Unknown) {
                param.type = *ResolveDefaultType(param.name);
            }
            ResolveTypeRef(param.type);
            std::shared_ptr<TypeRef> pType = types.Intern(param.type);
            if (param.isArray && !pType->IsArray()) {
                pType = types.MakeArray(pType, {}, true);
                param.type = *pType;
            }
            ValidateParamType(param, fn.location, false, false);
            builtParams.emplace_back(param.name, pType, param.isArray, param.byVal, param.isConst, static_cast<bool>(param.defaultValue),
                                     param.defaultValue && param.defaultValue->parenthesized, param.arrayDimensions, param.defaultValue);
        }

        Symbol *existing = symbols.RootScope()->LookupLocal(fn.name, SymbolKind::Function);
        if (!existing) {
            std::shared_ptr<TypeRef> fnType = types.Intern(fn.returnType);
            Symbol fnSymbol(SymbolKind::Function, fn.name, fnType, fn.location);
            fnSymbol.returnByRef = fn.returnByRef;
            fnSymbol.isDefFn = fn.isDefFn;
            fnSymbol.params = std::move(builtParams);
            symbols.RootScope()->Declare(std::move(fnSymbol));
            existing = symbols.RootScope()->LookupLocal(fn.name, SymbolKind::Function);
        } else {
            // FUNCTION and DEF FN share the same namespace: a function name may not
            // be both a FUNCTION and a DEF FN.
            if (existing->isDefFn != fn.isDefFn) {
                sink.Error("FUNCTION/DEF FN name conflict: " + fn.name, fn.location);
                return;
            }
            if (existing->hasBody) {
                sink.Error("Duplicate definition of FUNCTION " + fn.name, fn.location);
                return;
            }
            if (existing->isExternal) {
                sink.Error("External declaration of FUNCTION '" + fn.name + "' conflicts with its definition", fn.location);
                return;
            }
            if (!existing->isPrototype) {
                if (existing->type && existing->type->kind != TypeRef::Kind::Unknown && !ProcedureReturnTypesMatch(*existing->type, fn.returnType)) {
                    sink.Error("Return type of FUNCTION '" + fn.name + "' does not match declaration", fn.location);
                    return;
                }
                if (!MergeProcedureParams("FUNCTION", fn.name, builtParams, existing->params, fn.location)) {
                    return;
                }
            }
            existing->params = std::move(builtParams);
            existing->type = types.Intern(fn.returnType);
            existing->returnByRef = fn.returnByRef;
            existing->isPrototype = false;
            existing->isExternal = false;
            existing->libName.clear();
            existing->aliasName.clear();
            existing->isCdecl = false;
            existing->isStaticLib = false;
            existing->isDynamicLib = false;
            existing->isCustomTypeLib = false;
            existing->isLibraryBlock = false;
        }

        // Create a new scope for the FUNCTION body
        symbols.PushScope(fn.name);
        inFunction = true;
        currentFunctionName = fn.name;
        if (fn.isDefFn) {
            inDefFn = true;
        }
        ValidateFunctionReturnType(fn.returnType, fn.returnByRef, fn.location, false);
        returnType = types.Intern(fn.returnType);
        BeginLabelContext(fn.name);

        for (ParamDecl &param : fn.params) {
            if (param.type.kind == TypeRef::Kind::Unknown) {
                param.type = *ResolveDefaultType(param.name);
            }
            ResolveTypeRef(param.type);
            std::shared_ptr<TypeRef> pType = types.Intern(param.type);
            if (param.isArray && !pType->IsArray()) {
                pType = types.MakeArray(pType, {}, true);
                param.type = *pType;
            }
            if (showWarnings && !param.byVal && !param.isConst && param.defaultValue && !param.defaultValue->parenthesized) {
                sink.Warning("BYREF parameter '" + param.name + "' has a default value; omitted arguments will use a temporary copy", fn.location);
            }
            if (param.defaultValue) {
                AnalyzeExpr(*param.defaultValue);
            }
            Symbol paramSymbol(pType->IsArray() ? SymbolKind::Array : SymbolKind::Variable, param.name, pType, fn.location);
            paramSymbol.isDynamic = pType->dynamicArray;
            paramSymbol.isStatic = !pType->dynamicArray;
            paramSymbol.isConst = param.isConst;
            symbols.Declare(std::move(paramSymbol));
        }

        if (existing) {
            existing->type = returnType;
        }

        currentRoutineName = QBX::String::ToUpper(fn.name);

        activeRoutineArrayParams.clear();
        if (existing) {
            for (std::size_t i = 0; i < existing->params.size() && i < fn.params.size(); ++i) {
                ParamSpec &ps = existing->params[i];
                if (ps.isArray) {
                    activeRoutineArrayParams[QBX::String::ToUpper(ps.name)] = &ps;
                    openArrayParamDeclMap[{currentRoutineName, QBX::String::ToUpper(ps.name)}] = &fn.params[i];
                }
            }
        }

        Symbol fnResult(SymbolKind::Variable, fn.name, returnType, fn.location);
        symbols.Declare(std::move(fnResult));

        if (!fn.isDefFn) {
            std::string baseName(StripTypeSuffix(fn.name));
            if (!baseName.empty() && baseName != fn.name) {
                Symbol fnBaseResult(SymbolKind::Variable, baseName, returnType, fn.location);
                symbols.Declare(std::move(fnBaseResult));
            }
        }

        if (fn.body) {
            AnalyzeStmt(*fn.body);
        }
        activeRoutineArrayParams.clear();
        currentRoutineName.clear();

        if (existing) {
            existing->hasBody = true;
        }
        EndLabelContext();
        returnType.reset();
        inFunction = false;
        inDefFn = false;
        currentFunctionName.clear();
        --routineDepth;
        currentRoutineKey = std::move(prevRoutineKey);
        symbols.PopScope();
    }

    inline void SemanticAnalyzer::AnalyzeDeclare(DeclareStmt &decl) {
        // Procedural DECLARE statements are collected at module scope; their type
        // references should not be resolved against any enclosing routine's local TYPEs.
        std::string prevRoutineKey = currentRoutineKey;
        currentRoutineKey.clear();
        auto restoreRoutineKey = [&]() { currentRoutineKey = std::move(prevRoutineKey); };

        ValidateUserIdentifier(decl.name, decl.location);

        for (ParamDecl &param : decl.params) {
            ValidateUserIdentifier(param.name, decl.location);
        }

        ResolveTypeRef(decl.returnType);
        const bool isExternal = decl.isLibraryBlock || !decl.lib.empty() || !decl.alias.empty() || decl.isCdecl;
        if (!decl.isSub) {
            ValidateFunctionReturnType(decl.returnType, false, decl.location, isExternal);
        }
        const SymbolKind declKind = decl.isSub ? SymbolKind::Sub : SymbolKind::Function;

        std::shared_ptr<TypeRef> resolvedReturnType;
        if (decl.isSub) {
            resolvedReturnType = nullptr;
        } else if (decl.returnType.kind == TypeRef::Kind::Unknown) {
            resolvedReturnType = ResolveDefaultType(decl.name);
        } else {
            resolvedReturnType = types.Intern(decl.returnType);
        }
        if (!decl.isSub && resolvedReturnType) {
            decl.returnType = *resolvedReturnType;
        }

        std::vector<ParamSpec> declaredParams;
        declaredParams.reserve(decl.params.size());
        for (ParamDecl &param : decl.params) {
            if (param.type.kind == TypeRef::Kind::Unknown) {
                param.type = *ResolveDefaultType(param.name);
            }
            ResolveTypeRef(param.type);
            std::shared_ptr<TypeRef> pType = types.Intern(param.type);
            if (param.isArray && !pType->IsArray()) {
                pType = types.MakeArray(pType, {}, true);
                param.type = *pType;
            }
            // CONST is meaningful for user-defined procedures, but C linkage in DECLARE LIBRARY
            // does not carry the same contract, so ignore it for external declarations.
            const bool paramIsConst = isExternal ? false : param.isConst;
            ValidateParamType(param, decl.location, isExternal, true);
            declaredParams.emplace_back(param.name, pType, param.isArray, param.byVal, paramIsConst, static_cast<bool>(param.defaultValue),
                                        param.defaultValue && param.defaultValue->parenthesized, param.arrayDimensions, param.defaultValue);
        }

        Symbol *existing = symbols.RootScope()->LookupLocal(decl.name, declKind);
        if (!existing) {
            Symbol symbol(declKind, decl.name, resolvedReturnType, decl.location);
            symbol.originalName = decl.name;
            symbol.isExternal = isExternal;
            symbol.libName = decl.lib;
            symbol.aliasName = decl.alias;
            symbol.isStaticLib = decl.isStaticLib;
            symbol.isDynamicLib = decl.isDynamicLib;
            symbol.isCustomTypeLib = decl.isCustomTypeLib;
            symbol.isLibraryBlock = decl.isLibraryBlock;
            symbol.params = std::move(declaredParams);
            symbols.RootScope()->Declare(std::move(symbol));
            restoreRoutineKey();
            return;
        }

        const std::string kind = decl.isSub ? "SUB" : "FUNCTION";

        if (existing->hasBody) {
            // A definition already exists; this declaration must match it.
            if (isExternal) {
                sink.Error("External " + kind + " '" + decl.name + "' conflicts with its definition", decl.location);
                restoreRoutineKey();
                return;
            }
            if (!decl.isSub && existing->type && existing->type->kind != TypeRef::Kind::Unknown &&
                !ProcedureReturnTypesMatch(*existing->type, decl.returnType)) {
                sink.Error("Return type of " + kind + " '" + decl.name + "' does not match definition", decl.location);
                restoreRoutineKey();
                return;
            }
            if (!MergeProcedureParams(kind, decl.name, existing->params, declaredParams, decl.location)) {
                restoreRoutineKey();
                return;
            }
            existing->originalName = decl.name;
            existing->libName = decl.lib;
            existing->aliasName = decl.alias;
            existing->isCdecl = decl.isCdecl;
            existing->isStaticLib = decl.isStaticLib;
            existing->isDynamicLib = decl.isDynamicLib;
            existing->isCustomTypeLib = decl.isCustomTypeLib;
            existing->isLibraryBlock = decl.isLibraryBlock;
            if (!decl.isSub) {
                existing->type = resolvedReturnType;
            }
            restoreRoutineKey();
            return;
        }

        if (existing->isPrototype) {
            // The existing symbol was a placeholder from a hoisted definition; replace it
            // with this real declaration and let the actual definition match it later.
            existing->params = std::move(declaredParams);
            existing->isPrototype = false;
            existing->isExternal = isExternal;
            existing->originalName = decl.name;
            existing->libName = decl.lib;
            existing->aliasName = decl.alias;
            existing->isCdecl = decl.isCdecl;
            existing->isStaticLib = decl.isStaticLib;
            existing->isDynamicLib = decl.isDynamicLib;
            existing->isCustomTypeLib = decl.isCustomTypeLib;
            existing->isLibraryBlock = decl.isLibraryBlock;
            if (!decl.isSub) {
                existing->type = resolvedReturnType;
            }
            restoreRoutineKey();
            return;
        }

        // Two declarations for the same routine; they must agree.
        if (!decl.isSub && existing->type && existing->type->kind != TypeRef::Kind::Unknown && !ProcedureReturnTypesMatch(*existing->type, decl.returnType)) {
            sink.Error("Return type of " + kind + " '" + decl.name + "' does not match earlier declaration", decl.location);
            restoreRoutineKey();
            return;
        }
        if (!MergeProcedureParams(kind, decl.name, existing->params, declaredParams, decl.location)) {
            restoreRoutineKey();
            return;
        }

        for (size_t i = 0; i < existing->params.size(); ++i) {
            const TypeRef *exLeaf = existing->params[i].type ? LeafElementType(*existing->params[i].type) : nullptr;
            const TypeRef *decLeaf = declaredParams[i].type ? LeafElementType(*declaredParams[i].type) : nullptr;
            if (exLeaf && exLeaf->kind == TypeRef::Kind::Any && decLeaf && decLeaf->kind != TypeRef::Kind::Any) {
                existing->params[i].type = declaredParams[i].type;
            }
        }

        // Merge external attributes; if either declaration is external, the routine is.
        existing->isExternal = existing->isExternal || isExternal;
        existing->originalName = decl.name;
        if (!decl.lib.empty()) {
            existing->libName = decl.lib;
        }
        if (!decl.alias.empty()) {
            existing->aliasName = decl.alias;
        }
        if (decl.isCdecl) {
            existing->isCdecl = true;
        }
        existing->isStaticLib = existing->isStaticLib || decl.isStaticLib;
        existing->isDynamicLib = existing->isDynamicLib || decl.isDynamicLib;
        existing->isCustomTypeLib = existing->isCustomTypeLib || decl.isCustomTypeLib;
        existing->isLibraryBlock = existing->isLibraryBlock || decl.isLibraryBlock;
        if (!decl.isSub) {
            existing->type = resolvedReturnType;
        }
        restoreRoutineKey();
    }

    inline void SemanticAnalyzer::AnalyzeTypeDef(TypeDefStmt &td) {
        if (!ValidateUserIdentifier(td.name, td.location)) {
            return;
        }

        std::string typeKey = td.resolvedTypeName.empty() ? QBX::String::ToUpper(td.name) : td.resolvedTypeName;
        UserTypeInfo *info = const_cast<UserTypeInfo *>(types.FindUserType(typeKey));
        if (!info) {
            sink.Error("Internal error: TYPE '" + td.name + "' was not registered", td.location);
            return;
        }

        for (size_t i = 0; i < td.fields.size(); ++i) {
            TypeField &field = td.fields[i];
            // QB64-PE: keywords are fine as TYPE member names (always reached via '.').
            if (IsSingleLeadingUnderscore(field.name)) {
                ValidateUserIdentifier(field.name, field.location.line ? field.location : td.location);
            }
            if (field.type.kind == TypeRef::Kind::Unknown) {
                sink.Error("Type field '" + field.name + "' is missing a type", td.location);
            }
            if (field.type.kind == TypeRef::Kind::Any) {
                sink.Error("Type field '" + field.name + "' cannot have type 'ANY'", td.location);
            } else if (field.type.kind == TypeRef::Kind::UserType) {
                ResolveTypeRef(field.type);
                if (!types.FindUserType(field.type.userTypeName)) {
                    sink.Error("Unknown type '" + field.type.userTypeName + "'", td.location);
                }
            }
            std::vector<TypeRef::Dimension> dims;
            if (!field.dimensions.empty()) {
                dims.reserve(field.dimensions.size());
            }

            // Evaluate bounds and apply OPTION BASE
            for (TypeField::DimensionSpec &dim : field.dimensions) {
                bool boundsValid = true;
                if (dim.lowerExpr) {
                    AnalyzeExpr(*dim.lowerExpr);
                    ConstValue lowerValue;
                    if (EvalConstExpr(*dim.lowerExpr, lowerValue) && !lowerValue.isString && !lowerValue.isFloat) {
                        dim.lower = lowerValue.intValue;
                    } else {
                        sink.Error("TYPE array lower bound must be a constant integer expression", dim.lowerExpr->location);
                        boundsValid = false;
                    }
                } else if (!dim.lowerExplicit) {
                    dim.lower = optionBase;
                }

                if (dim.upperExpr) {
                    AnalyzeExpr(*dim.upperExpr);
                    ConstValue upperValue;
                    if (EvalConstExpr(*dim.upperExpr, upperValue) && !upperValue.isString && !upperValue.isFloat) {
                        dim.upper = upperValue.intValue;
                    } else {
                        sink.Error("TYPE array upper bound must be a constant integer expression", dim.upperExpr->location);
                        boundsValid = false;
                    }
                } else if (dim.unspecified) {
                    dim.upper = static_cast<int64_t>(optionBase) - 1LL;
                }

                if (boundsValid && !dim.unspecified && dim.upper < dim.lower) {
                    SourceLocation loc = dim.upperExpr ? dim.upperExpr->location : td.location;
                    sink.Error("TYPE array upper bound must be >= lower bound", loc);
                }

                dims.push_back(TypeRef::Dimension{dim.lower, dim.upper});
            }
            if (info && i < info->fields.size()) {
                std::shared_ptr<TypeRef> resolvedType = types.Intern(field.type);
                if (info->fields[i].type && info->fields[i].type->IsArray()) {
                    resolvedType = types.MakeArray(resolvedType, std::move(dims), info->fields[i].type->dynamicArray);
                }
                info->fields[i].type = resolvedType;
            }
        }
    }

    inline void SemanticAnalyzer::AnalyzeEnumDef(EnumDefStmt &stmt) {
        if (!ValidateUserIdentifier(stmt.name, stmt.location)) {
            return;
        }

        std::string enumKey = QBX::String::ToUpper(stmt.name);
        const EnumInfo *existing = types.FindEnum(enumKey);
        if (!existing) {
            return;
        }

        int64_t nextValue = 0;
        uint64_t nextUintValue = 0;
        bool isUnsigned = stmt.underlyingType.IsUnsigned();

        EnumInfo updatedInfo = *existing;
        updatedInfo.members.clear();

        for (size_t i = 0; i < stmt.members.size(); ++i) {
            auto &member = stmt.members[i];
            ValidateUserIdentifier(member.name, member.location);
            if (member.valueExpr) {
                AnalyzeExpr(*member.valueExpr);
                ConstValue val;
                if (!EvalConstExpr(*member.valueExpr, val) || val.isString || val.isFloat) {
                    sink.Error("Value for enum member '" + member.name + "' must be an integer constant", member.location);
                } else {
                    val = CastConstValue(val, stmt.underlyingType);
                    member.evaluatedValue = val.intValue;
                    member.evaluatedUint = val.uintValue;
                    member.isUnsigned = isUnsigned;
                    nextValue = val.intValue + 1;
                    nextUintValue = val.uintValue + 1;
                }
            } else {
                member.evaluatedValue = nextValue;
                member.evaluatedUint = nextUintValue;
                member.isUnsigned = isUnsigned;
                nextValue++;
                nextUintValue++;
            }

            EnumMemberInfo mInfo;
            mInfo.name = member.name;
            mInfo.value = member.evaluatedValue;
            mInfo.uintValue = member.evaluatedUint;
            mInfo.isUnsigned = isUnsigned;
            mInfo.location = member.location;
            updatedInfo.members.push_back(std::move(mInfo));
            types.RegisterEnum(updatedInfo);
        }
    }

    inline void SemanticAnalyzer::AnalyzeIf(IfStmt &ifStmt) {
        for (IfBranch &branch : ifStmt.branches) {
            if (branch.condition) {
                AnalyzeExpr(*branch.condition);
            }
            if (branch.body) {
                AnalyzeStmt(*branch.body);
            }
        }
    }

    inline void SemanticAnalyzer::AnalyzeSelect(SelectStmt &sel) {
        if (sel.testExpr) {
            AnalyzeExpr(*sel.testExpr);
        }

        for (CaseClause &clause : sel.cases) {
            for (CaseClause::Range &range : clause.ranges) {
                if (range.low) {
                    AnalyzeExpr(*range.low);
                }
                if (range.high.has_value() && range.high.value()) {
                    AnalyzeExpr(*range.high.value());
                }
            }
            if (clause.body) {
                AnalyzeStmt(*clause.body);
            }
        }
    }

    inline void SemanticAnalyzer::AnalyzeFor(ForStmt &forStmt) {
        ValidateUserIdentifier(forStmt.var, forStmt.location);

        Symbol *loopVarSym = symbols.Lookup(forStmt.var, SymbolKind::Variable);
        if (!loopVarSym) {
            std::shared_ptr<TypeRef> loopVarType = TypeRefFromSuffix(forStmt.var);
            if (!loopVarType) {
                loopVarType = ResolveDefaultType(forStmt.var);
            }
            forStmt.varType = loopVarType;
            Symbol loopVarSymbol(SymbolKind::Variable, forStmt.var, loopVarType, forStmt.location);
            if (inDefFn) {
                symbols.RootScope()->Declare(std::move(loopVarSymbol));
            } else {
                symbols.Declare(std::move(loopVarSymbol));
            }
        } else {
            if (loopVarSym->isConst) {
                sink.Error("FOR loop control variable cannot be a CONST parameter", forStmt.location);
            }
            if (loopVarSym->type) {
                forStmt.varType = loopVarSym->type;
            }
        }

        if (forStmt.start) {
            AnalyzeExpr(*forStmt.start);
        }
        if (forStmt.limit) {
            AnalyzeExpr(*forStmt.limit);
        }
        if (forStmt.step.has_value() && forStmt.step.value()) {
            AnalyzeExpr(*forStmt.step.value());
        }
        if (forStmt.body) {
            AnalyzeStmt(*forStmt.body);
        }
    }

    inline void SemanticAnalyzer::AnalyzeDoLoop(DoLoopStmt &doLoop) {
        if (doLoop.preCondition.has_value() && doLoop.preCondition.value()) {
            AnalyzeExpr(*doLoop.preCondition.value());
        }
        if (doLoop.body) {
            AnalyzeStmt(*doLoop.body);
        }
        if (doLoop.postCondition.has_value() && doLoop.postCondition.value()) {
            AnalyzeExpr(*doLoop.postCondition.value());
        }
    }

    inline void SemanticAnalyzer::AnalyzeWhile(WhileStmt &whl) {
        if (whl.condition) {
            AnalyzeExpr(*whl.condition);
        }
        if (whl.body) {
            AnalyzeStmt(*whl.body);
        }
    }

    inline std::string SemanticAnalyzer::CanonicalLabel(std::string_view raw) {
        return QBX::String::ToUpperIdentifier(raw);
    }

    inline void SemanticAnalyzer::BeginLabelContext(std::string_view routineName) {
        LabelContext ctx;
        ctx.routine = std::string(routineName);
        labelContexts.push_back(std::move(ctx));
    }

    inline void SemanticAnalyzer::EndLabelContext() {
        if (labelContexts.empty()) {
            return;
        }

        const LabelContext &ctx = labelContexts.back();
        for (const auto &ref : ctx.referenced) {
            if (ctx.declared.find(ref.first) == ctx.declared.end()) {
                sink.Error("Label '" + ref.first + "' not defined", ref.second);
            }
        }

        labelContexts.pop_back();
    }

    inline void SemanticAnalyzer::RegisterLabel(std::string_view label, const SourceLocation &loc) {
        if (labelContexts.empty()) {
            return;
        }

        std::string canonical = CanonicalLabel(label);
        if (canonical.empty()) {
            sink.Error("invalid label", loc);
            return;
        }

        auto inserted = labelContexts.back().declared.insert(canonical);
        if (!inserted.second) {
            sink.Error("Duplicate label (" + std::string(label) + ")", loc);
        }
    }

    inline void SemanticAnalyzer::RegisterJumpTarget(std::string_view label, const SourceLocation &loc) {
        if (labelContexts.empty()) {
            return;
        }

        std::string canonical = CanonicalLabel(label);
        if (canonical.empty()) {
            sink.Error("invalid label target", loc);
            return;
        }

        labelContexts.back().referenced.emplace_back(canonical, loc);
    }

    inline void SemanticAnalyzer::AnalyzeOpen(OpenStmt &open) {
        if (open.legacyModeExpr) {
            AnalyzeExpr(*open.legacyModeExpr);
        }
        if (open.fileName) {
            AnalyzeExpr(*open.fileName);
        }
        if (open.fileNum.has_value() && open.fileNum.value()) {
            AnalyzeExpr(*open.fileNum.value());
        }
        if (open.recLen.has_value() && open.recLen.value()) {
            AnalyzeExpr(*open.recLen.value());
        }
    }

    inline void SemanticAnalyzer::AnalyzeClose(CloseStmt &close) {
        for (ExprPtr &fileNum : close.fileNums) {
            if (fileNum) {
                AnalyzeExpr(*fileNum);
            }
        }
    }

    inline void SemanticAnalyzer::AnalyzeGetPut(GetPutStmt &gp) {
        auto analyzeCoord = [this](Coordinate &coord) {
            if (coord.x) {
                AnalyzeExpr(*coord.x);
            }
            if (coord.y) {
                AnalyzeExpr(*coord.y);
            }
        };

        if (gp.isGraphics) {
            analyzeCoord(gp.start);
            if (gp.isGet) {
                analyzeCoord(gp.end);
            }
            if (gp.array) {
                // GET/PUT graphics statements reference the array itself, not a scalar
                // variable with the same base name. Bind a bare VariableExpr to the
                // array symbol before AnalyzeExpr would otherwise create an implicit
                // scalar variable for it.
                if (auto *var = dynamic_cast<VariableExpr *>(gp.array.get())) {
                    Symbol *arraySym = LookupArray(var->name);
                    if (arraySym && arraySym->type) {
                        var->type = arraySym->type;
                    } else {
                        AnalyzeExpr(*gp.array);
                    }
                } else {
                    AnalyzeExpr(*gp.array);
                }
                if (gp.isGet && !CheckLvalue(*gp.array)) {
                    std::string arrName = ExpressionName(*gp.array);
                    if (arrName.empty()) {
                        sink.Error("GET target array must be assignable", gp.array->location);
                    } else {
                        sink.Error("GET target array '" + arrName + "' must be assignable", gp.array->location);
                    }
                }
            }
            if (!gp.isGet && gp.border) {
                AnalyzeExpr(*gp.border);
            }
            if (!gp.isGet && !gp.action.empty()) {
                const std::string upper = QBX::String::ToUpper(gp.action);
                if (upper != Keyword::K_PSET && upper != Keyword::K_PRESET && upper != Keyword::K_XOR && upper != Keyword::K_AND && upper != Keyword::K_OR) {
                    sink.Error("Invalid PUT action '" + gp.action + "'", gp.array ? gp.array->location : gp.location);
                }
            }
            return;
        }

        if (gp.fileNum) {
            AnalyzeExpr(*gp.fileNum);
        }
        if (gp.recNum.has_value() && gp.recNum.value()) {
            AnalyzeExpr(*gp.recNum.value());
        }
        if (gp.variable) {
            AnalyzeExpr(*gp.variable);
            if (gp.isGet && !CheckLvalue(*gp.variable)) {
                std::string varName = ExpressionName(*gp.variable);
                if (varName.empty()) {
                    sink.Error("GET target variable must be assignable", gp.variable->location);
                } else {
                    sink.Error("GET target '" + varName + "' must be assignable", gp.variable->location);
                }
            }
        }
    }

    inline void SemanticAnalyzer::AnalyzeGraphicsLine(LineStmt &line) {
        auto analyzeCoord = [this](Coordinate &coord) {
            if (coord.x) {
                AnalyzeExpr(*coord.x);
            }
            if (coord.y) {
                AnalyzeExpr(*coord.y);
            }
        };
        analyzeCoord(line.start);
        analyzeCoord(line.end);
        if (line.color) {
            AnalyzeExpr(*line.color);
        }
        if (line.styleExpr) {
            AnalyzeExpr(*line.styleExpr);
        }
    }

    inline void SemanticAnalyzer::AnalyzeCircle(CircleStmt &circle) {
        if (circle.center.x) {
            AnalyzeExpr(*circle.center.x);
        }
        if (circle.center.y) {
            AnalyzeExpr(*circle.center.y);
        }
        if (circle.radius) {
            AnalyzeExpr(*circle.radius);
        }
        if (circle.color) {
            AnalyzeExpr(*circle.color);
        }
        if (circle.startAngle) {
            AnalyzeExpr(*circle.startAngle);
        }
        if (circle.endAngle) {
            AnalyzeExpr(*circle.endAngle);
        }
        if (circle.aspect) {
            AnalyzeExpr(*circle.aspect);
        }
    }

    inline void SemanticAnalyzer::AnalyzePaint(PaintStmt &paint) {
        if (paint.center.x) {
            AnalyzeExpr(*paint.center.x);
        }
        if (paint.center.y) {
            AnalyzeExpr(*paint.center.y);
        }
        if (paint.fill) {
            AnalyzeExpr(*paint.fill);
        }
        if (paint.border) {
            AnalyzeExpr(*paint.border);
        }
    }

    inline void SemanticAnalyzer::AnalyzePalette(PaletteStmt &palette) {
        if (palette.isUsing) {
            if (palette.usingArray) {
                if (auto *var = dynamic_cast<VariableExpr *>(palette.usingArray.get())) {
                    const Symbol *sym = LookupArray(var->name);
                    if (sym && sym->type) {
                        var->type = sym->type;
                        palette.usingArray->type = sym->type;
                    } else {
                        sink.Error("PALETTE USING requires an array", var->location);
                    }
                } else {
                    AnalyzeExpr(*palette.usingArray);
                }
            }
            if (palette.usingStart) {
                AnalyzeExpr(*palette.usingStart);
            }
            if (palette.usingCount) {
                AnalyzeExpr(*palette.usingCount);
            }
        } else {
            if (palette.attribute) {
                AnalyzeExpr(*palette.attribute);
            }
            if (palette.color) {
                AnalyzeExpr(*palette.color);
            }
        }
    }

    inline void SemanticAnalyzer::AnalyzePset(PsetStmt &pset) {
        if (pset.point.x) {
            AnalyzeExpr(*pset.point.x);
        }
        if (pset.point.y) {
            AnalyzeExpr(*pset.point.y);
        }
        if (pset.color) {
            AnalyzeExpr(*pset.color);
        }
    }

    inline void SemanticAnalyzer::AnalyzeWindow(WindowStmt &window) {
        if (!window.reset) {
            if (window.start.x) {
                AnalyzeExpr(*window.start.x);
            }
            if (window.start.y) {
                AnalyzeExpr(*window.start.y);
            }
            if (window.end.x) {
                AnalyzeExpr(*window.end.x);
            }
            if (window.end.y) {
                AnalyzeExpr(*window.end.y);
            }
        }
    }

    inline void SemanticAnalyzer::AnalyzeView(ViewStmt &view) {
        if (!view.reset) {
            if (view.start.x) {
                AnalyzeExpr(*view.start.x);
            }
            if (view.start.y) {
                AnalyzeExpr(*view.start.y);
            }
            if (view.end.x) {
                AnalyzeExpr(*view.end.x);
            }
            if (view.end.y) {
                AnalyzeExpr(*view.end.y);
            }
        }
        if (view.fill) {
            AnalyzeExpr(*view.fill);
        }
        if (view.border) {
            AnalyzeExpr(*view.border);
        }
    }

    inline void SemanticAnalyzer::AnalyzeViewPrint(ViewPrintStmt &viewPrint) {
        if (viewPrint.topLine) {
            AnalyzeExpr(**viewPrint.topLine);
        }
        if (viewPrint.bottomLine) {
            AnalyzeExpr(**viewPrint.bottomLine);
        }
    }

    inline void SemanticAnalyzer::AnalyzeMapTriangle(MapTriangleStmt &mt) {
        auto analyzePoint = [this](MapPoint &p) {
            if (p.x) {
                AnalyzeExpr(*p.x);
            }
            if (p.y) {
                AnalyzeExpr(*p.y);
            }
            if (p.hasZ && p.z) {
                AnalyzeExpr(*p.z);
            }
        };
        for (MapPoint &p : mt.source) {
            analyzePoint(p);
        }
        if (mt.sourceImage) {
            AnalyzeExpr(*mt.sourceImage);
        }
        for (MapPoint &p : mt.dest) {
            analyzePoint(p);
        }
        if (mt.destImage) {
            AnalyzeExpr(*mt.destImage);
        }
    }

    inline void SemanticAnalyzer::AnalyzeDepthBuffer(DepthBufferStmt &db) {
        if (db.handle) {
            AnalyzeExpr(*db.handle);
        }
    }

    inline void SemanticAnalyzer::AnalyzePutImage(PutImageStmt &pi) {
        auto analyzeCoord = [this](Coordinate &coord) {
            if (coord.x) {
                AnalyzeExpr(*coord.x);
            }
            if (coord.y) {
                AnalyzeExpr(*coord.y);
            }
        };
        if (pi.destCoordGiven) {
            analyzeCoord(pi.destStart);
        }
        if (pi.destRectGiven) {
            analyzeCoord(pi.destEnd);
        }
        if (pi.sourceHandle) {
            AnalyzeExpr(*pi.sourceHandle);
        }
        if (pi.destHandle) {
            AnalyzeExpr(*pi.destHandle);
        }
        if (pi.sourceCoordGiven) {
            analyzeCoord(pi.sourceStart);
        }
        if (pi.sourceRectGiven) {
            analyzeCoord(pi.sourceEnd);
        }
    }

    inline void SemanticAnalyzer::AnalyzeData(DataStmt &) {}

    inline void SemanticAnalyzer::AnalyzeRead(ReadStmt &read) {
        for (ExprPtr &target : read.targets) {
            if (target) {
                AnalyzeExpr(*target);
                if (!CheckLvalue(*target)) {
                    std::string targetName = ExpressionName(*target);
                    if (targetName.empty()) {
                        sink.Error("READ target must be an assignable variable", target->location);
                    } else {
                        sink.Error("READ target '" + targetName + "' must be an assignable variable", target->location);
                    }
                }
            }
        }
    }

    inline void SemanticAnalyzer::AnalyzeCommon(CommonStmt &common) {
        for (DimDecl &decl : common.vars) {
            ValidateUserIdentifier(decl.name, common.location);
            if (decl.memberObject) {
                // Member-array syntax is not meaningful in SHARED.
                AnalyzeExpr(*decl.memberObject);
                continue;
            }

            ResolveTypeRef(decl.type);

            // Resolve the SHARED variable's type from suffix, AS, or DEF* table.
            std::shared_ptr<TypeRef> type;
            if (decl.type.kind != TypeRef::Kind::Unknown) {
                if (decl.type.kind == TypeRef::Kind::UserType) {
                    if (types.FindUserType(decl.type.userTypeName)) {
                        type = types.Intern(decl.type);
                    } else {
                        sink.Error("Unknown type '" + decl.type.userTypeName + "'", common.location);
                        type = BuiltinType::Single();
                    }
                } else if (decl.type.kind == TypeRef::Kind::Any) {
                    sink.Error("Variable '" + decl.name + "' cannot have type 'ANY'", common.location);
                    type = BuiltinType::Single();
                } else {
                    type = types.Intern(decl.type);
                }
            } else if (std::shared_ptr<TypeRef> suffixType = TypeRefFromSuffix(decl.name)) {
                type = suffixType;
            } else {
                type = ResolveDefaultType(decl.name);
            }

            if (!decl.dimensions.empty()) {
                std::vector<TypeRef::Dimension> dims;
                dims.reserve(decl.dimensions.size());
                bool hasUnspecified = false;
                for (DimDecl::DimSpec &spec : decl.dimensions) {
                    if (spec.unspecified) {
                        hasUnspecified = true;
                        dims.push_back(TypeRef::Dimension{optionBase, static_cast<int64_t>(optionBase) - 1LL});
                        continue;
                    }
                    int64_t lower = optionBase;
                    int64_t upper = static_cast<int64_t>(optionBase) - 1LL;
                    bool lowerKnown = false;
                    bool upperKnown = false;
                    if (spec.lower.has_value() && spec.lower.value()) {
                        AnalyzeExpr(*spec.lower.value());
                        ConstValue lowerValue;
                        if (EvalConstExpr(*spec.lower.value(), lowerValue) && !lowerValue.isString && !lowerValue.isFloat) {
                            lower = lowerValue.isUnsigned ? static_cast<int64_t>(lowerValue.uintValue) : lowerValue.intValue;
                            lowerKnown = true;
                        }
                    } else {
                        lowerKnown = true; // optionBase
                    }
                    if (spec.upper) {
                        AnalyzeExpr(*spec.upper);
                        ConstValue upperValue;
                        if (EvalConstExpr(*spec.upper, upperValue) && !upperValue.isString && !upperValue.isFloat) {
                            upper = upperValue.isUnsigned ? static_cast<int64_t>(upperValue.uintValue) : upperValue.intValue;
                            upperKnown = true;
                        }
                    }
                    if (lowerKnown && upperKnown && upper < lower) {
                        sink.Error("Invalid array bounds in SHARED", decl.name.empty() ? common.location : spec.upper->location);
                    }
                    dims.push_back(TypeRef::Dimension{lower, upper});
                }
                if (decl.forceFixedArray && decl.forceDynamicArray) {
                    sink.Error("Array cannot be both _STATIC and _DYNAMIC", common.location);
                }
                if (decl.forceFixedArray && hasUnspecified) {
                    sink.Error("_STATIC arrays must specify explicit bounds", common.location);
                }
                const bool defaultDynamic = ArraysDynamicAt(common.location);
                const bool wantsStatic = decl.forceFixedArray || (!decl.forceDynamicArray && !hasUnspecified && !defaultDynamic);
                const bool arrayDynamic = decl.forceDynamicArray || hasUnspecified || (!wantsStatic && defaultDynamic);
                type = types.MakeArray(type, std::move(dims), arrayDynamic);
            }
            decl.resolvedType = type;

            Symbol *existing = symbols.RootScope() ? symbols.RootScope()->LookupLocal(decl.name) : nullptr;
            if (existing) {
                if (!decl.dimensions.empty() && existing->kind != SymbolKind::Array) {
                    sink.Error("Variable '" + decl.name + "' is already defined as a non-array", common.location);
                }
                if (existing->commonBlock.empty()) {
                    existing->commonBlock = common.blockName;
                }
                if (decl.isShared && symbols.CurrentScope() != symbols.RootScope()) {
                    Symbol alias = *existing;
                    alias.isShared = true;
                    symbols.CurrentScope()->Declare(std::move(alias));
                }
            } else {
                Symbol symbol(decl.dimensions.empty() ? SymbolKind::Variable : SymbolKind::Array, decl.name, type, common.location);
                symbol.commonBlock = common.blockName;
                symbol.isShared = false;
                symbols.RootScope()->Declare(symbol);

                if (decl.isShared && symbols.CurrentScope() != symbols.RootScope()) {
                    symbol.isShared = true;
                    symbols.CurrentScope()->Declare(std::move(symbol));
                }
            }
        }
    }

    inline void SemanticAnalyzer::AnalyzeShared(SharedStmt &shared) {
        if (symbols.CurrentScope() == symbols.RootScope()) {
            sink.Error("SHARED not allowed outside of SUB/FUNCTION", shared.location);
            return;
        }

        for (DimDecl &decl : shared.vars) {
            ValidateUserIdentifier(decl.name, shared.location);
            if (decl.memberObject) {
                // Member-array syntax is not meaningful in SHARED.
                AnalyzeExpr(*decl.memberObject);
                continue;
            }

            ResolveTypeRef(decl.type);

            // Resolve the SHARED variable's type from suffix, AS, or DEF* table.
            std::shared_ptr<TypeRef> type;
            if (decl.type.kind != TypeRef::Kind::Unknown) {
                if (decl.type.kind == TypeRef::Kind::UserType) {
                    if (types.FindUserType(decl.type.userTypeName)) {
                        type = types.Intern(decl.type);
                    } else {
                        sink.Error("Unknown type '" + decl.type.userTypeName + "'", shared.location);
                        type = BuiltinType::Single();
                    }
                } else if (decl.type.kind == TypeRef::Kind::Any) {
                    sink.Error("Variable '" + decl.name + "' cannot have type 'ANY'", shared.location);
                    type = BuiltinType::Single();
                } else {
                    type = types.Intern(decl.type);
                }
            } else if (std::shared_ptr<TypeRef> suffixType = TypeRefFromSuffix(decl.name)) {
                type = suffixType;
            } else {
                type = ResolveDefaultType(decl.name);
            }

            if (!decl.dimensions.empty()) {
                std::vector<TypeRef::Dimension> dims;
                dims.reserve(decl.dimensions.size());
                bool hasUnspecified = false;
                for (DimDecl::DimSpec &spec : decl.dimensions) {
                    if (spec.unspecified) {
                        hasUnspecified = true;
                        dims.push_back(TypeRef::Dimension{optionBase, static_cast<int64_t>(optionBase) - 1LL});
                        continue;
                    }
                    int64_t lower = optionBase;
                    int64_t upper = static_cast<int64_t>(optionBase) - 1LL;
                    bool lowerKnown = false;
                    bool upperKnown = false;
                    if (spec.lower.has_value() && spec.lower.value()) {
                        AnalyzeExpr(*spec.lower.value());
                        ConstValue lowerValue;
                        if (EvalConstExpr(*spec.lower.value(), lowerValue) && !lowerValue.isString && !lowerValue.isFloat) {
                            lower = lowerValue.isUnsigned ? static_cast<int64_t>(lowerValue.uintValue) : lowerValue.intValue;
                            lowerKnown = true;
                        }
                    } else {
                        lowerKnown = true; // optionBase
                    }
                    if (spec.upper) {
                        AnalyzeExpr(*spec.upper);
                        ConstValue upperValue;
                        if (EvalConstExpr(*spec.upper, upperValue) && !upperValue.isString && !upperValue.isFloat) {
                            upper = upperValue.isUnsigned ? static_cast<int64_t>(upperValue.uintValue) : upperValue.intValue;
                            upperKnown = true;
                        }
                    }
                    if (lowerKnown && upperKnown && upper < lower) {
                        sink.Error("Invalid array bounds in SHARED", decl.name.empty() ? shared.location : spec.upper->location);
                    }
                    dims.push_back(TypeRef::Dimension{lower, upper});
                }
                if (decl.forceFixedArray && decl.forceDynamicArray) {
                    sink.Error("Array cannot be both _STATIC and _DYNAMIC", shared.location);
                }
                if (decl.forceFixedArray && hasUnspecified) {
                    sink.Error("_STATIC arrays must specify explicit bounds", shared.location);
                }
                const bool defaultDynamic = ArraysDynamicAt(shared.location);
                const bool wantsStatic = decl.forceFixedArray || (!decl.forceDynamicArray && !hasUnspecified && !defaultDynamic);
                const bool arrayDynamic = decl.forceDynamicArray || hasUnspecified || (!wantsStatic && defaultDynamic);
                type = types.MakeArray(type, std::move(dims), arrayDynamic);
            }
            decl.resolvedType = type;

            // SHARED references a module-level variable. If it is already declared
            // at the root scope, alias it in the current scope.
            // Otherwise, declare it at root so later references resolve consistently,
            // and also alias it locally.
            SymbolKind declKind = decl.dimensions.empty() ? SymbolKind::Variable : SymbolKind::Array;
            Symbol *existing = symbols.RootScope() ? symbols.RootScope()->LookupLocal(decl.name, declKind) : nullptr;
            if (!existing && symbols.RootScope()) {
                existing = symbols.RootScope()->LookupLocal(decl.name);
            }
            if (existing) {
                // Verify array vs variable if explicitly requested
                if (!decl.dimensions.empty() && existing->kind != SymbolKind::Array) {
                    sink.Error("Variable '" + decl.name + "' is already defined as a non-array", shared.location);
                } else if (decl.dimensions.empty() && existing->kind == SymbolKind::Array) {
                    sink.Error("Variable '" + decl.name + "' is already defined as an array", shared.location);
                }
                decl.resolvedType = existing->type;
                Symbol alias = *existing;
                alias.isShared = true;
                symbols.CurrentScope()->Declare(std::move(alias));
            } else {
                Symbol symbol(decl.dimensions.empty() ? SymbolKind::Variable : SymbolKind::Array, decl.name, type, shared.location);
                symbol.isShared = false;
                if (symbol.kind == SymbolKind::Array && type && type->IsArray()) {
                    symbol.isDynamic = type->dynamicArray;
                    symbol.isStatic = !type->dynamicArray;
                }
                symbols.RootScope()->Declare(symbol);

                symbol.isShared = true;
                symbols.CurrentScope()->Declare(std::move(symbol));
            }
        }
    }

    inline void SemanticAnalyzer::AnalyzeExpr(Expr &expr) {
        if (auto *lit = dynamic_cast<IntLiteralExpr *>(&expr)) {
            AnalyzeIntLiteral(*lit);
        } else if (auto *lit = dynamic_cast<FloatLiteralExpr *>(&expr)) {
            AnalyzeFloatLiteral(*lit);
        } else if (auto *lit = dynamic_cast<StringLiteralExpr *>(&expr)) {
            AnalyzeStringLiteral(*lit);
        } else if (auto *var = dynamic_cast<VariableExpr *>(&expr)) {
            AnalyzeVariable(*var);
        } else if (auto *unary = dynamic_cast<UnaryExpr *>(&expr)) {
            AnalyzeUnary(*unary);
        } else if (auto *bin = dynamic_cast<BinaryExpr *>(&expr)) {
            AnalyzeBinary(*bin);
        } else if (auto *call = dynamic_cast<CallExpr *>(&expr)) {
            AnalyzeCall(*call);
        } else if (auto *idx = dynamic_cast<IndexExpr *>(&expr)) {
            AnalyzeIndex(*idx);
        } else if (auto *mem = dynamic_cast<MemberExpr *>(&expr)) {
            AnalyzeMember(*mem);
        } else if (auto *cast = dynamic_cast<CastExpr *>(&expr)) {
            // expr AS type — user-supplied type annotation or cast
            if (cast->inner) {
                AnalyzeExpr(*cast->inner);
            }
            ResolveTypeRef(cast->targetType);
            cast->type = types.Intern(cast->targetType);
        } else if (auto *typeLit = dynamic_cast<TypeLiteralExpr *>(&expr)) {
            ResolveTypeRef(typeLit->typeValue);
            typeLit->type = types.Intern(typeLit->typeValue);
        } else if (auto *initList = dynamic_cast<InitializerListExpr *>(&expr)) {
            for (auto &elem : initList->elements) {
                if (elem) {
                    AnalyzeExpr(*elem);
                }
            }
            initList->type = nullptr; // Untyped until checked against target
        }
    }

    inline void SemanticAnalyzer::AnalyzeIntLiteral(IntLiteralExpr &lit) {
        if (!lit.numericSuffix.empty()) {
            const std::string decorated = std::string("_") + lit.numericSuffix;
            if (std::shared_ptr<TypeRef> suffixType = TypeRefFromSuffix(decorated)) {
                lit.type = suffixType;
                return;
            }
        }

        // QB64-PE literal typing by magnitude: INTEGER, LONG, _INTEGER64, _UNSIGNED _INTEGER64.
        const long double v = lit.numericValue;
        constexpr long double int16Min = static_cast<long double>(std::numeric_limits<int16_t>::min());
        constexpr long double int16Max = static_cast<long double>(std::numeric_limits<int16_t>::max());
        constexpr long double int32Min = static_cast<long double>(std::numeric_limits<int32_t>::min());
        constexpr long double int32Max = static_cast<long double>(std::numeric_limits<int32_t>::max());
        constexpr long double int64Min = static_cast<long double>(std::numeric_limits<int64_t>::min());
        constexpr long double int64Max = static_cast<long double>(std::numeric_limits<int64_t>::max());
        constexpr long double uint64Max = static_cast<long double>(std::numeric_limits<uint64_t>::max());

        if (v >= int16Min && v <= int16Max) {
            lit.type = BuiltinType::Integer();
        } else if (v >= int32Min && v <= int32Max) {
            lit.type = BuiltinType::Long();
        } else if (v >= int64Min && v <= int64Max) {
            lit.type = BuiltinType::Integer64();
        } else if (v >= 0.0L && v <= uint64Max) {
            lit.type = BuiltinType::UnsignedInt64();
        } else {
            lit.type = BuiltinType::Integer64();
        }
    }

    inline void SemanticAnalyzer::AnalyzeFloatLiteral(FloatLiteralExpr &lit) {
        // Explicit type suffix wins.
        if (!lit.numericSuffix.empty()) {
            const std::string decorated = std::string("_") + lit.numericSuffix;
            if (std::shared_ptr<TypeRef> suffixType = TypeRefFromSuffix(decorated)) {
                // _FLOAT (##) is a float literal suffix in QB64-PE.
                if (suffixType->kind == TypeRef::Kind::Float) {
                    lit.type = suffixType;
                    return;
                }
                if (suffixType->IsFloatingPoint()) {
                    lit.type = suffixType;
                    return;
                }
            }
        }

        // Explicit exponent flavor: E is SINGLE, D is DOUBLE, F is _FLOAT.
        if (lit.exponentMarker == 'E') {
            lit.type = BuiltinType::Single();
            return;
        }
        if (lit.exponentMarker == 'D') {
            lit.type = BuiltinType::Double();
            return;
        }
        if (lit.exponentMarker == 'F') {
            lit.type = BuiltinType::Float();
            return;
        }

        // Decimal literals with no exponent: SINGLE if <= 7 significant digits,
        // otherwise DOUBLE. This matches QB64-PE's choice of C++ cast.
        const int32_t sigDigits = CountSignificantDigits(lit.rawText);
        if (sigDigits <= 7) {
            lit.type = BuiltinType::Single();
        } else {
            lit.type = BuiltinType::Double();
        }
    }

    inline void SemanticAnalyzer::AnalyzeStringLiteral(StringLiteralExpr &lit) {
        lit.type = BuiltinType::String();
    }

    inline Symbol *SemanticAnalyzer::LookupArray(std::string_view name) {
        return const_cast<Symbol *>(static_cast<const SemanticAnalyzer *>(this)->LookupArray(name));
    }

    // QB64-PE: `name$` also names a variable declared `AS STRING * n`.
    [[nodiscard]] inline bool SuffixKindMatches(TypeRef::Kind declared, TypeRef::Kind suffix) noexcept {
        return declared == suffix || (suffix == TypeRef::Kind::String && declared == TypeRef::Kind::FixedString);
    }

    inline const Symbol *SemanticAnalyzer::LookupArray(std::string_view name) const {
        const Symbol *symbol = symbols.Lookup(name, SymbolKind::Array);
        if (!symbol) {
            std::string baseName(StripTypeSuffix(name));
            if (baseName != name) {
                if (const Symbol *baseSymbol = LookupArray(baseName)) {
                    if (baseSymbol->type && baseSymbol->type->IsArray() && baseSymbol->type->elementType) {
                        TypeRef suffixType = TypeRefValueFromSuffix(name);
                        if (SuffixKindMatches(baseSymbol->type->elementType->kind, suffixType.kind)) {
                            symbol = baseSymbol;
                        }
                    }
                }
            }
        }
        return symbol;
    }

    inline void SemanticAnalyzer::AnalyzeVariable(VariableExpr &var) {
        Symbol *symbol = symbols.Lookup(var.name);
        if (!symbol) {
            std::string baseName(StripTypeSuffix(var.name));
            if (baseName != var.name) {
                // The variable has an explicit type suffix. Reuse the base name
                // if it already exists with the same type, or if it is an array
                // whose element type matches the suffix.
                Symbol *baseSymbol = symbols.Lookup(baseName);
                if (baseSymbol && baseSymbol->type) {
                    TypeRef suffixType = TypeRefValueFromSuffix(var.name);
                    if (SuffixKindMatches(baseSymbol->type->kind, suffixType.kind)) {
                        symbol = baseSymbol;
                        var.name = baseSymbol->name; // suffixed alias -> declared variable
                    } else if (baseSymbol->type->IsArray() && baseSymbol->type->elementType && SuffixKindMatches(baseSymbol->type->elementType->kind, suffixType.kind)) {
                        symbol = baseSymbol;
                    }
                }
            }
            if (!symbol) {
                std::shared_ptr<TypeRef> defaultType = ResolveDefaultType(var.name);
                for (std::string_view suffix : kQbLookupSuffixes) {
                    std::string candidate = baseName + std::string(suffix);
                    Symbol *candidateSymbol = symbols.Lookup(candidate);
                    if (!candidateSymbol) {
                        continue;
                    }
                    // Functions, subs, and constants are matched regardless of suffix type, so a
                    // declared FUNCTION name& can be called as Name without a suffix.
                    if (candidateSymbol->kind == SymbolKind::Function || candidateSymbol->kind == SymbolKind::Sub ||
                        candidateSymbol->kind == SymbolKind::Constant) {
                        symbol = candidateSymbol;
                        break;
                    }
                    // Only reuse a non-procedure suffixed symbol if its type matches the default type
                    // for this name (e.g. DEFINT i can alias i%, but dat must not alias dat$).
                    TypeRef suffixType = TypeRefValueFromSuffix(candidate);
                    if (suffixType.kind == TypeRef::Kind::Unknown || suffixType.kind == defaultType->kind) {
                        symbol = candidateSymbol;
                        break;
                    }
                }
            }
        }

        if (symbol) {
            // A plain variable reference (not an indexing expression) must not bind to
            // an array symbol with the same base name; QB allows a scalar and an array
            // to share a base name (e.g. DIM B(63) and B = 0 are distinct).
            if (symbol->type && symbol->type->IsArray()) {
                symbol = nullptr;
            } else {
                if (symbol->kind == SymbolKind::Function || symbol->kind == SymbolKind::Sub) {
                    symbol->isReferenced = true;
                }
                if (symbol->kind == SymbolKind::Function) {
                    // An unparenthesised function name is a zero-argument call. Emit the
                    // same default-argument warnings/errors as an explicit Foo() call,
                    // unless the name refers to the current function's result variable.
                    bool isCurrent = false;
                    if (inFunction && !currentFunctionName.empty()) {
                        std::string currentUpper = QBX::String::ToUpper(currentFunctionName);
                        std::string symbolUpper = QBX::String::ToUpper(symbol->name);
                        isCurrent = currentUpper == symbolUpper;
                    }
                    if (!isCurrent) {
                        for (size_t i = 0; i < symbol->params.size(); ++i) {
                            ParamSpec &param = symbol->params[i];
                            if (!param.byVal) {
                                if (param.hasDefault) {
                                    if (showWarnings && !param.defaultParenthesized && !param.isConst) {
                                        sink.Warning("using default value for BYREF parameter '" + param.name + "'; the default is passed by value",
                                                     var.location);
                                    }
                                } else {
                                    sink.Error("Missing argument '" + param.name + "' for call to '" + var.name + "'", var.location);
                                }
                                continue;
                            }
                            if (!param.hasDefault) {
                                sink.Error("Missing argument '" + param.name + "' for call to '" + var.name + "'", var.location);
                            }
                        }
                    }
                }
                var.type = symbol->type ? symbol->type : BuiltinType::Single();
                return;
            }
        }

        if (std::shared_ptr<TypeRef> builtinType = Builtins::Get().ReturnType(var.builtinId)) {
            int32_t minArgs = Builtins::Get().MinArgs(var.builtinId);
            if (minArgs > 0) {
                sink.Error("Built-in function '" + var.name + "' requires " + std::to_string(minArgs) + " argument(s)", var.location);
            }
            var.type = builtinType;
            return;
        }

        if (var.builtinId != BuiltinId::None) {
            if (!Builtins::Get().IsStatementBuiltin(var.builtinId) || var.builtinId == BuiltinId::MemGet) {
                int32_t minArgs = Builtins::Get().MinArgs(var.builtinId);
                sink.Error("Built-in function '" + var.name + "' requires " + std::to_string(minArgs) + " argument(s)", var.location);
            } else {
                sink.Error("Built-in statement '" + var.name + "' cannot be used as an expression", var.location);
            }
            var.type = BuiltinType::Single();
            return;
        }

        // Single leading underscores are reserved for QBX64/QB64-PE internal keywords,
        // procedures, and constants. Only registered internal constants (already resolved above)
        // or callable built-ins with a return value may appear in expressions.
        if (IsSingleLeadingUnderscore(var.name)) {
            if (IsReservedInternalName(var.name)) {
                var.type = ResolveDefaultType(var.name);
            } else if (var.builtinId != BuiltinId::None) {
                sink.Error("Built-in statement '" + var.name + "' cannot be used as an expression", var.location);
                var.type = BuiltinType::Single();
            } else if (Lexer::ClassifyWord(var.name) != KeywordClass::None) {
                sink.Error("Keyword '" + var.name + "' cannot be used as an expression", var.location);
                var.type = BuiltinType::Single();
            } else {
                sink.Error("Identifier '" + var.name + "' is reserved for internal use", var.location);
                var.type = BuiltinType::Single();
            }
            return;
        }

        if (requireExplicitVariables) {
            sink.Error("Variable '" + var.name + "' must be declared (OPTION _EXPLICIT)", var.location);
            var.type = BuiltinType::Single();
            return;
        }

        std::string varUpper = QBX::String::ToUpper(var.name);
        if (varUpper.size() >= 2 && varUpper.substr(0, 2) == Keyword::K_FN) {
            sink.Error("Function not defined: " + var.name, var.location);
            var.type = ResolveDefaultType(var.name);
            return;
        }

        if (!ValidateUserIdentifier(var.name, var.location)) {
            var.type = BuiltinType::Single();
            return;
        }

        var.type = ResolveDefaultType(var.name);
        Symbol implicit(SymbolKind::Variable, var.name, var.type, var.location);
        if (inDefFn) {
            // DEF FN bodies share module-level variables unless they are parameters or
            // declared with STATIC, so implicitly referenced variables go to root scope.
            symbols.RootScope()->Declare(std::move(implicit));
        } else {
            symbols.Declare(std::move(implicit));
        }
    }

    inline void SemanticAnalyzer::AnalyzeUnary(UnaryExpr &unary) {
        if (unary.operand) {
            AnalyzeExpr(*unary.operand);
            if (unary.operand->type) {
                unary.type = types.UnaryResultType(unary.op, *unary.operand->type);
            }
        }
    }

    inline void SemanticAnalyzer::AnalyzeBinary(BinaryExpr &bin) {
        if (bin.left) {
            AnalyzeExpr(*bin.left);
        }
        if (bin.right) {
            AnalyzeExpr(*bin.right);
        }
        if (bin.left && bin.right && bin.left->type && bin.right->type) {
            bin.type = types.BinaryResultType(*bin.left->type, bin.op, *bin.right->type);
            if (!bin.type) {
                bin.type = BuiltinType::Single();
            }
        }
    }

    inline void SemanticAnalyzer::AnalyzeCall(CallExpr &call) {
        std::string upper = QBX::String::ToUpper(call.name);
        const BuiltinInfo *builtin = Builtins::Get().Lookup(call.builtinId);

        auto analyzeArgs = [&](Expr *skip = nullptr) {
            for (ExprPtr &arg : call.args) {
                if (arg && arg.get() != skip) {
                    AnalyzeExpr(*arg);
                }
            }
        };

        if (builtin && builtin->id != BuiltinId::None) {
            if (!builtin->returnType && Builtins::Get().IsStatementBuiltin(builtin->id) && builtin->id != BuiltinId::MemGet) {
                sink.Error("SUB '" + call.name + "' cannot be called as a function", call.location);
                call.type = BuiltinType::Single();
                return;
            }
            int32_t minArgs = Builtins::Get().MinArgs(builtin->id);
            int32_t maxArgs = Builtins::Get().MaxArgs(builtin->id);
            if (static_cast<int32_t>(call.args.size()) < minArgs) {
                sink.Error("Built-in function '" + call.name + "' requires at least " + std::to_string(minArgs) + " argument(s)", call.location);
                call.type = builtin->returnType ? builtin->returnType : BuiltinType::Single();
                return;
            }
            if (maxArgs >= 0 && static_cast<int32_t>(call.args.size()) > maxArgs) {
                sink.Error("Built-in function '" + call.name + "' accepts at most " + std::to_string(maxArgs) + " argument(s)", call.location);
                call.type = builtin->returnType ? builtin->returnType : BuiltinType::Single();
                return;
            }

            switch (builtin->id) {
            case BuiltinId::Len: {
                if (call.args.size() == 1 && call.args[0]) {
                    // LEN(TypeName) — sizeof-style type size (including compound types
                    // such as _UNSIGNED LONG, _BIT * 7, and UDT names).
                    if (auto *typeLit = dynamic_cast<TypeLiteralExpr *>(call.args[0].get())) {
                        if (typeLit->typeValue.kind == TypeRef::Kind::String) {
                            sink.Error("LEN cannot be used with type 'STRING'", typeLit->location);
                        } else if (typeLit->typeValue.kind == TypeRef::Kind::Unknown) {
                            sink.Error("Unknown type '" + typeLit->typeValue.userTypeName + "' in LEN", typeLit->location);
                        } else if (typeLit->typeValue.kind == TypeRef::Kind::FixedString) {
                            int64_t resolvedLength = 0;
                            if (ResolveFixedLength(typeLit->typeValue, typeLit->location, resolvedLength)) {
                                typeLit->typeValue.fixedLength = static_cast<uint32_t>(resolvedLength);
                                typeLit->typeValue.fixedLengthName.clear();
                            }
                        } else if (!typeLit->typeValue.fixedLengthName.empty() &&
                                   (typeLit->typeValue.kind == TypeRef::Kind::Bit || typeLit->typeValue.kind == TypeRef::Kind::UnsignedBit)) {
                            int64_t resolvedLength = 0;
                            if (ResolveFixedLength(typeLit->typeValue, typeLit->location, resolvedLength)) {
                                typeLit->typeValue.fixedLength = static_cast<uint32_t>(resolvedLength);
                                typeLit->typeValue.fixedLengthName.clear();
                            }
                        }
                        call.type = BuiltinType::Long();
                        return;
                    }

                    // LEN(UDT_Name) or LEN(NumericType) where the type is a bare identifier.
                    if (auto *var = dynamic_cast<VariableExpr *>(call.args[0].get())) {
                        Symbol *sym = symbols.Lookup(var->name);
                        if (!sym) {
                            sym = LookupArray(var->name);
                        }
                        if (!sym && symbols.RootScope()) {
                            sym = symbols.RootScope()->LookupLocal(var->name);
                        }
                        if (sym && sym->type && sym->type->IsArray()) {
                            var->type = sym->type;
                            call.type = BuiltinType::Long();
                            return;
                        }
                        if (!sym) {
                            TypeRef resolved;
                            if (TryResolveLenTypeToken(var->name, resolved)) {
                                if (resolved.kind == TypeRef::Kind::String || resolved.kind == TypeRef::Kind::FixedString) {
                                    sink.Error("LEN cannot be used with type '" + resolved.TypeName() + "'", var->location);
                                } else {
                                    auto typeLit = std::make_unique<TypeLiteralExpr>();
                                    typeLit->location = var->location;
                                    typeLit->typeValue = std::move(resolved);
                                    call.args[0] = std::move(typeLit);
                                }
                                call.type = BuiltinType::Long();
                                return;
                            }
                            std::string upper = QBX::String::ToUpper(var->name);
                            if (KeywordFromName(upper) == TokenKind::KwExtUnsigned) {
                                sink.Error("Incomplete type specifier '" + var->name + "' in LEN", var->location);
                                call.type = BuiltinType::Long();
                                return;
                            }
                        }
                    }

                    // LEN(UDT_Name.Member) — query the size of a UDT field by type name.
                    if (auto *member = dynamic_cast<MemberExpr *>(call.args[0].get())) {
                        TypeRef resolved;
                        if (TryResolveLenMemberType(*member, resolved)) {
                            if (resolved.kind != TypeRef::Kind::Unknown) {
                                auto typeLit = std::make_unique<TypeLiteralExpr>();
                                typeLit->location = member->location;
                                typeLit->typeValue = std::move(resolved);
                                call.args[0] = std::move(typeLit);
                            }
                            call.type = BuiltinType::Long();
                            return;
                        }
                    }
                }
                analyzeArgs();
                call.type = BuiltinType::Long();
                return;
            }
            case BuiltinId::Lbound:
            case BuiltinId::Ubound: {
                if (!call.args.empty() && call.args[0]) {
                    if (auto *var = dynamic_cast<VariableExpr *>(call.args[0].get())) {
                        Symbol *sym = symbols.Lookup(var->name);
                        if (!sym) {
                            sym = LookupArray(var->name);
                        }
                        if (!sym && symbols.RootScope()) {
                            sym = symbols.RootScope()->LookupLocal(var->name);
                        }
                        if (sym && sym->type && sym->type->IsArray()) {
                            var->type = sym->type;
                        } else {
                            AnalyzeExpr(*call.args[0]);
                        }
                    } else {
                        AnalyzeExpr(*call.args[0]);
                    }
                    for (std::size_t i = 1; i < call.args.size(); ++i) {
                        if (call.args[i]) {
                            AnalyzeExpr(*call.args[i]);
                        }
                    }
                }
                call.type = BuiltinType::Long();
                return;
            }
            case BuiltinId::MemGet: {
                if (call.args.size() == 3) {
                    if (auto *typeLit = dynamic_cast<TypeLiteralExpr *>(call.args[2].get())) {
                        if (call.args[0]) {
                            AnalyzeExpr(*call.args[0]);
                        }
                        if (call.args[1]) {
                            AnalyzeExpr(*call.args[1]);
                        }
                        call.type = types.Intern(typeLit->typeValue);
                        return;
                    }
                }
                analyzeArgs();
                sink.Error("SUB '" + call.name + "' cannot be called as a function without a type argument", call.location);
                call.type = BuiltinType::Single();
                return;
            }
            case BuiltinId::Iif: {
                analyzeArgs();
                if (call.args.size() != 3) {
                    sink.Error("_IIF requires exactly 3 arguments", call.location);
                    call.type = BuiltinType::Single();
                    return;
                }
                if (call.args[1] && call.args[2] && call.args[1]->type && call.args[2]->type) {
                    if (call.args[1]->type->kind == call.args[2]->type->kind) {
                        call.type = call.args[1]->type;
                    } else {
                        call.type = types.BinaryResultType(*call.args[1]->type, TokenKind::Eq, *call.args[2]->type);
                    }
                }
                if (!call.type) {
                    sink.Error("Type mismatch in _IIF branches", call.location);
                    call.type = BuiltinType::Single();
                }
                return;
            }
            case BuiltinId::Rol:
            case BuiltinId::Ror:
            case BuiltinId::Shl:
            case BuiltinId::Shr: {
                analyzeArgs();
                if (!call.args.empty() && call.args[0] && call.args[0]->type) {
                    call.type = call.args[0]->type;
                } else {
                    call.type = BuiltinType::Long();
                }
                return;
            }
            case BuiltinId::ReadBit:
            case BuiltinId::SetBit:
            case BuiltinId::ResetBit:
            case BuiltinId::ToggleBit: {
                analyzeArgs();
                if (!call.args.empty() && call.args[0] && call.args[0]->type && !call.args[0]->type->IsNumeric()) {
                    sink.Error("Expected numeric type for first argument to '" + std::string(call.name) + "'", call.location);
                }
                if (call.args.size() > 1 && call.args[1] && call.args[1]->type && !call.args[1]->type->IsNumeric()) {
                    sink.Error("Expected numeric type for second argument to '" + std::string(call.name) + "'", call.location);
                }
                if (call.builtinId == BuiltinId::ReadBit) {
                    call.type = BuiltinType::Long();
                } else if (!call.args.empty() && call.args[0] && call.args[0]->type) {
                    call.type = call.args[0]->type;
                } else {
                    call.type = BuiltinType::Long();
                }
                return;
            }
            case BuiltinId::Offset: {
                if (call.args.size() == 1 && call.args[0]) {
                    AnalyzeExpr(*call.args[0]);
                    call.type = BuiltinType::UnsignedInt64();
                    return;
                }
                break;
            }
            case BuiltinId::Mem:
            case BuiltinId::MemElement: {
                if (call.args.size() == 1 && call.args[0]) {
                    AnalyzeExpr(*call.args[0]);
                    call.type = BuiltinType::MakeBuiltin(TypeRef::Kind::Mem);
                    return;
                }
                break;
            }
            case BuiltinId::MemExists: {
                if (call.args.size() == 1 && call.args[0]) {
                    AnalyzeExpr(*call.args[0]);
                    if (call.args[0]->type && call.args[0]->type->kind != TypeRef::Kind::Mem) {
                        sink.Error("Type mismatch: _MEMEXISTS argument must be _MEM", call.args[0]->location);
                    }
                    call.type = BuiltinType::Long();
                    return;
                }
                break;
            }
            case BuiltinId::DroppedFile: {
                if (call.args.size() > 1) {
                    sink.Error("_DROPPEDFILE$ requires at most one argument", call.location);
                }
                analyzeArgs();
                call.type = BuiltinType::String();
                return;
            }
            case BuiltinId::ErrorMessage: {
                if (call.args.size() == 1 && call.args[0]) {
                    AnalyzeExpr(*call.args[0]);
                    if (call.args[0]->type && call.args[0]->type->IsString()) {
                        sink.Error("_ERRORMESSAGE$ argument must be numeric", call.args[0]->location);
                    }
                }
                call.type = BuiltinType::String();
                return;
            }
            case BuiltinId::MkString: {
                if (call.args.size() != 2 || !call.args[0] || !call.args[1]) {
                    sink.Error("_MK$ requires two arguments: _MK$(type, value)", call.location);
                    call.type = BuiltinType::String();
                    return;
                }
                AnalyzeExpr(*call.args[0]);
                AnalyzeExpr(*call.args[1]);
                auto *typeLit = dynamic_cast<TypeLiteralExpr *>(call.args[0].get());
                if (!typeLit) {
                    sink.Error("_MK$ first argument must be a numeric type", call.args[0]->location);
                } else if (typeLit->typeValue.kind == TypeRef::Kind::Unknown || typeLit->typeValue.IsString() ||
                           typeLit->typeValue.kind == TypeRef::Kind::Mem) {
                    sink.Error("_MK$ type must be a numeric type", call.args[0]->location);
                } else if (call.args[1]->type && !call.args[1]->type->IsNumeric()) {
                    sink.Error("_MK$ second argument must be a numeric value", call.args[1]->location);
                }
                call.type = BuiltinType::String();
                return;
            }
            case BuiltinId::Cv: {
                if (call.args.size() != 2 || !call.args[0] || !call.args[1]) {
                    sink.Error("_CV requires two arguments: _CV(type, stringValue$)", call.location);
                    call.type = BuiltinType::Double();
                    return;
                }
                AnalyzeExpr(*call.args[0]);
                AnalyzeExpr(*call.args[1]);
                auto *typeLit = dynamic_cast<TypeLiteralExpr *>(call.args[0].get());
                if (!typeLit) {
                    sink.Error("_CV first argument must be a numeric type", call.args[0]->location);
                    call.type = BuiltinType::Double();
                    return;
                }
                if (typeLit->typeValue.kind == TypeRef::Kind::Unknown || typeLit->typeValue.IsString() || typeLit->typeValue.kind == TypeRef::Kind::Mem) {
                    sink.Error("_CV type must be a numeric type", call.args[0]->location);
                    call.type = BuiltinType::Double();
                    return;
                }
                if (!call.args[1]->type || !call.args[1]->type->IsString()) {
                    sink.Error("_CV second argument must be a string value", call.args[1]->location);
                    call.type = BuiltinType::Double();
                    return;
                }
                call.type = typeLit->type ? typeLit->type : types.Intern(typeLit->typeValue);
                return;
            }
            case BuiltinId::Inp: {
                analyzeArgs();
                if (!call.args.empty() && call.args[0] && call.args[0]->type) {
                    const TypeRef &argType = *call.args[0]->type;
                    if (!argType.IsNumeric() && argType.kind != TypeRef::Kind::Offset && argType.kind != TypeRef::Kind::UnsignedOffset) {
                        sink.Error("Type mismatch: port in INP function must be numeric", call.args[0]->location);
                    }
                }
                call.type = BuiltinType::Integer();
                return;
            }
            case BuiltinId::Seek: {
                analyzeArgs();
                if (call.args.size() != 1) {
                    sink.Error("SEEK function expects 1 argument", call.location);
                } else if (call.args[0] && call.args[0]->type && !call.args[0]->type->IsNumeric() && call.args[0]->type->kind != TypeRef::Kind::Offset &&
                           call.args[0]->type->kind != TypeRef::Kind::UnsignedOffset) {
                    sink.Error("Type mismatch: file number in SEEK function must be numeric", call.args[0]->location);
                }
                call.type = BuiltinType::Integer64();
                return;
            }
            case BuiltinId::IoctlDollar: {
                analyzeArgs();
                if (call.args.size() != 1 || !call.args[0]) {
                    sink.Error("IOCTL$ function expects 1 argument", call.location);
                } else if (call.args[0]->type && !call.args[0]->type->IsNumeric() && call.args[0]->type->kind != TypeRef::Kind::Offset &&
                           call.args[0]->type->kind != TypeRef::Kind::UnsignedOffset) {
                    sink.Error("Type mismatch: file number in IOCTL$ function must be numeric", call.args[0]->location);
                }
                call.type = BuiltinType::String();
                return;
            }
            case BuiltinId::FileAttr: {
                analyzeArgs();
                if (call.args.size() != 2 || !call.args[0] || !call.args[1]) {
                    sink.Error("FILEATTR function expects 2 arguments", call.location);
                } else {
                    if (call.args[0]->type && !call.args[0]->type->IsNumeric() && call.args[0]->type->kind != TypeRef::Kind::Offset &&
                        call.args[0]->type->kind != TypeRef::Kind::UnsignedOffset) {
                        sink.Error("Type mismatch: file number in FILEATTR function must be numeric", call.args[0]->location);
                    }
                    if (call.args[1]->type && !call.args[1]->type->IsNumeric() && call.args[1]->type->kind != TypeRef::Kind::Offset &&
                        call.args[1]->type->kind != TypeRef::Kind::UnsignedOffset) {
                        sink.Error("Type mismatch: attribute in FILEATTR function must be numeric", call.args[1]->location);
                    }
                }
                call.type = BuiltinType::Integer64();
                return;
            }
            case BuiltinId::Loc: {
                analyzeArgs();
                if (call.args.size() != 1) {
                    sink.Error("LOC function expects 1 argument", call.location);
                } else if (call.args[0] && call.args[0]->type && !call.args[0]->type->IsNumeric() && call.args[0]->type->kind != TypeRef::Kind::Offset &&
                           call.args[0]->type->kind != TypeRef::Kind::UnsignedOffset) {
                    sink.Error("Type mismatch: file number in LOC function must be numeric", call.args[0]->location);
                }
                call.type = BuiltinType::Integer64();
                return;
            }
            case BuiltinId::Lof: {
                analyzeArgs();
                if (call.args.size() != 1) {
                    sink.Error("LOF function expects 1 argument", call.location);
                } else if (call.args[0] && call.args[0]->type && !call.args[0]->type->IsNumeric() && call.args[0]->type->kind != TypeRef::Kind::Offset &&
                           call.args[0]->type->kind != TypeRef::Kind::UnsignedOffset) {
                    sink.Error("Type mismatch: file number in LOF function must be numeric", call.args[0]->location);
                }
                call.type = BuiltinType::Integer64();
                return;
            }
            case BuiltinId::InputDollar: {
                analyzeArgs();
                if (call.args.empty() || call.args.size() > 2) {
                    sink.Error("INPUT$ function accepts 1 or 2 arguments", call.location);
                } else {
                    if (call.args[0] && call.args[0]->type && !call.args[0]->type->IsNumeric()) {
                        sink.Error("Type mismatch: count in INPUT$ must be numeric", call.args[0]->location);
                    }
                    if (call.args.size() == 2 && call.args[1] && call.args[1]->type && !call.args[1]->type->IsNumeric() &&
                        call.args[1]->type->kind != TypeRef::Kind::Offset && call.args[1]->type->kind != TypeRef::Kind::UnsignedOffset) {
                        sink.Error("Type mismatch: file number in INPUT$ must be numeric", call.args[1]->location);
                    }
                }
                call.type = BuiltinType::String();
                return;
            }
            case BuiltinId::Asc: {
                analyzeArgs();
                if (call.args.empty() || call.args.size() > 2) {
                    sink.Error("ASC function accepts 1 or 2 arguments", call.location);
                } else {
                    if (call.args[0] && call.args[0]->type && !call.args[0]->type->IsString()) {
                        sink.Error("Type mismatch: expected STRING for first argument to ASC", call.args[0]->location);
                    }
                    if (call.args.size() == 2 && call.args[1] && call.args[1]->type && !call.args[1]->type->IsNumeric()) {
                        sink.Error("Type mismatch: position in ASC function must be numeric", call.args[1]->location);
                    }
                }
                call.type = BuiltinType::Long();
                return;
            }
            case BuiltinId::Pos: {
                analyzeArgs();
                if (call.args.size() != 1) {
                    sink.Error("POS function expects 1 argument", call.location);
                } else if (call.args[0] && call.args[0]->type && !call.args[0]->type->IsNumeric()) {
                    sink.Error("Type mismatch: argument in POS function must be numeric", call.args[0]->location);
                }
                call.type = BuiltinType::Long();
                return;
            }
            case BuiltinId::Pen: {
                analyzeArgs();
                if (call.args.size() != 1) {
                    sink.Error("PEN function expects 1 argument", call.location);
                } else if (call.args[0] && call.args[0]->type && !call.args[0]->type->IsNumeric()) {
                    sink.Error("Type mismatch: argument in PEN function must be numeric", call.args[0]->location);
                }
                call.type = BuiltinType::Long();
                return;
            }
            case BuiltinId::Fre: {
                analyzeArgs();
                if (call.args.size() != 1) {
                    sink.Error("FRE function expects 1 argument", call.location);
                } else if (call.args[0] && call.args[0]->type && !call.args[0]->type->IsNumeric() && !call.args[0]->type->IsString()) {
                    sink.Error("Type mismatch: argument in FRE function must be numeric or STRING", call.args[0]->location);
                }
                call.type = BuiltinType::Single();
                return;
            }
            default: {
                // Simple builtins: analyze arguments and use the registry's return type.
                analyzeArgs();
                if (auto mathType = ResolveMathReturnType(builtin->id, call.args)) {
                    call.type = mathType;
                    return;
                }
                if (builtin->returnType) {
                    call.type = builtin->returnType;
                } else {
                    call.type = BuiltinType::Single();
                }
                return;
            }
            }
        }

        Symbol *symbol = symbols.LookupSubOrFunction(call.name);
        if (symbol) {
            symbol->isReferenced = true;
        }

        for (size_t i = 0; i < call.args.size(); ++i) {
            ExprPtr &arg = call.args[i];
            if (arg) {
                AnalyzeExpr(*arg);
            }

            if (!symbol || i >= symbol->params.size() || !arg) {
                continue;
            }

            ParamSpec &param = symbol->params[i];
            // UDT-scoped AS ANY refinement — same logic as AnalyzeCallStmt.
            const TypeRef *paramLeaf = param.type ? LeafElementType(*param.type) : nullptr;
            if (!symbol->isExternal && paramLeaf && paramLeaf->kind == TypeRef::Kind::Any && arg && arg->type) {
                if (param.isArray) {
                    const TypeRef *argArrayType = GetExprArrayType(*arg);
                    const TypeRef *argElemType = GetExprArrayElementType(*arg);
                    if (!argArrayType || !argElemType) {
                        sink.Error("Argument for array parameter '" + param.name + "' must be an array", arg->location);
                        continue;
                    }
                    if (argElemType->kind == TypeRef::Kind::UserType) {
                        symbol->params[i].type = types.Intern(*argArrayType);
                        if (symbol->params[i].arrayDimensions <= 0) {
                            symbol->params[i].arrayDimensions = GetExprArrayDimensionCount(*arg);
                        }
                    } else {
                        sink.Error("Parameter '" + param.name +
                                       "' declared AS ANY can only accept a User-Defined Type (UDT) argument; "
                                       "using a primitive type with AS ANY is not permitted in BASIC procedure declarations",
                                   arg->location);
                        continue;
                    }
                } else {
                    if (GetExprArrayType(*arg) != nullptr) {
                        sink.Error("Cannot pass array to scalar parameter '" + param.name + "'", arg->location);
                        continue;
                    }
                    if (arg->type->kind == TypeRef::Kind::UserType) {
                        symbol->params[i].type = arg->type;
                    } else {
                        sink.Error("Parameter '" + param.name +
                                       "' declared AS ANY can only accept a User-Defined Type (UDT) argument; "
                                       "using a primitive type with AS ANY is not permitted in BASIC procedure declarations",
                                   arg->location);
                        continue;
                    }
                }
            }
            if (param.isArray && arg) {
                if (!ValidateArrayArgument(*arg, param, symbol->name, symbol->isExternal, arg->location)) {
                    continue;
                }
            }
            // QBX64: BYREF parameters accept literals/expressions by creating temporaries,
            // matching QB64-PE. Reject only values that cannot be turned into a temp.
            if (!param.byVal && arg) {
                if (!IsByRefArgumentValid(*arg, param, false)) {
                    if (auto *innerCall = dynamic_cast<const CallExpr *>(arg.get()); innerCall && innerCall->builtinId == BuiltinId::Iif) {
                        sink.Error("BYREF argument must be assignable expression", arg->location);
                    } else {
                        sink.Error("BYREF parameter '" + param.name + "' requires an assignable argument", arg->location);
                    }
                } else if (!param.isConst) {
                    WarnByRefTemporary(arg.get(), param, arg->location);
                }
            }
        }

        if (builtin && builtin->returnType) {
            if (auto mathType = ResolveMathReturnType(builtin->id, call.args)) {
                call.type = mathType;
                return;
            }
            call.type = builtin->returnType;
            return;
        }

        if (Symbol *directSymbol = LookupArray(call.name)) {
            call.name = directSymbol->name; // a suffixed alias (arr%() for arr() AS INTEGER) names the declared array
            if (directSymbol->type && directSymbol->type->IsArray() && directSymbol->type->elementType) {
                call.type = directSymbol->type->elementType;
            } else {
                call.type = BuiltinType::Single();
            }
            if (!call.args.empty()) {
                auto it = activeRoutineArrayParams.find(QBX::String::ToUpper(directSymbol->name));
                if (it != activeRoutineArrayParams.end()) {
                    RecordArrayParamUsage({currentRoutineName, it->first}, static_cast<int32_t>(call.args.size()), call.location);
                }
            }
            return;
        }

        if (symbol) {
            if (call.args.size() > symbol->params.size()) {
                call.type = symbol->type ? symbol->type : BuiltinType::Single();
                return;
            }

            for (size_t i = call.args.size(); i < symbol->params.size(); ++i) {
                ParamSpec &param = symbol->params[i];
                if (!param.byVal) {
                    if (param.hasDefault) {
                        if (showWarnings && !param.defaultParenthesized && !param.isConst) {
                            sink.Warning("using default value for BYREF parameter '" + param.name + "'; the default is passed by value", call.location);
                        }
                    } else {
                        sink.Error("Missing argument '" + param.name + "' for call to '" + call.name + "'", call.location);
                    }
                    continue;
                }
                if (!param.hasDefault) {
                    sink.Error("Missing argument '" + param.name + "' for call to '" + call.name + "'", call.location);
                }
            }

            call.type = symbol->type ? symbol->type : BuiltinType::Single();
            return;
        }

        if (upper.size() >= 2 && upper.substr(0, 2) == Keyword::K_FN) {
            sink.Error("Function not defined: " + call.name, call.location);
            call.type = ResolveDefaultType(call.name);
            return;
        }
        if (!call.args.empty()) {
            // Single leading underscores are reserved for QBX64/QB64-PE internals.
            if (IsSingleLeadingUnderscore(call.name)) {
                if (IsReservedInternalName(call.name)) {
                    call.type = ResolveDefaultType(call.name);
                } else if (call.builtinId != BuiltinId::None) {
                    sink.Error("Built-in statement '" + call.name + "' cannot be used as a function", call.location);
                    call.type = BuiltinType::Single();
                } else if (Lexer::ClassifyWord(call.name) != KeywordClass::None) {
                    sink.Error("Keyword '" + call.name + "' cannot be used as a function", call.location);
                    call.type = BuiltinType::Single();
                } else {
                    sink.Error("Identifier '" + call.name + "' is reserved for internal use", call.location);
                    call.type = BuiltinType::Single();
                }
                return;
            }
            if (requireExplicitArrays) {
                sink.Error("Array '" + call.name + "' must be declared (OPTION _EXPLICITARRAY)", call.location);
                call.type = BuiltinType::Single();
                return;
            }

            TypeRef implicitElem = *ResolveDefaultType(call.name);
            auto elemType = types.Intern(implicitElem);
            std::vector<TypeRef::Dimension> dims;
            dims.push_back(TypeRef::Dimension{optionBase, 10});
            bool implicitDynamic = ArraysDynamicAt(call.location);
            auto arrayType = types.MakeArray(elemType, std::move(dims), implicitDynamic);
            Symbol implicit(SymbolKind::Array, call.name, arrayType, call.location);
            implicit.isDynamic = implicitDynamic;
            implicit.isStatic = !implicitDynamic;
            implicit.isImplicit = true;
            symbols.Declare(std::move(implicit));
            call.type = elemType;
            return;
        }
        if (IsSingleLeadingUnderscore(call.name) && !IsReservedInternalName(call.name)) {
            if (call.builtinId != BuiltinId::None) {
                sink.Error("Built-in statement '" + call.name + "' cannot be used as a function", call.location);
            } else if (Lexer::ClassifyWord(call.name) != KeywordClass::None) {
                sink.Error("Keyword '" + call.name + "' cannot be used as a function", call.location);
            } else {
                sink.Error("Identifier '" + call.name + "' is reserved for internal use", call.location);
            }
            call.type = BuiltinType::Single();
            return;
        }
        call.type = ResolveDefaultType(call.name);
    }

    inline bool SemanticAnalyzer::TryResolveLenTypeToken(std::string_view token, TypeRef &out) const {
        std::string upper = QBX::String::ToUpper(token);

        if (StripTypeSuffix(token) != token) {
            std::string strippedUpper = QBX::String::ToUpper(StripTypeSuffix(token));
            const TokenKind strippedKind = KeywordFromName(strippedUpper);
            switch (strippedKind) {
            case TokenKind::KwInteger:
            case TokenKind::KwLong:
            case TokenKind::KwExtInteger64:
            case TokenKind::KwSingle:
            case TokenKind::KwDouble:
            case TokenKind::KwExtFloat:
            case TokenKind::KwString:
            case TokenKind::KwExtByte:
            case TokenKind::KwExtOffset:
            case TokenKind::KwExtMem:
            case TokenKind::KwExtBit:
                out = TypeRefValueFromSuffix(token);
                return out.kind != TypeRef::Kind::Unknown;
            default:
                return false;
            }
        }

        TypeRef t;
        switch (KeywordFromName(upper)) {
        case TokenKind::KwInteger:
            t.kind = TypeRef::Kind::Integer;
            break;
        case TokenKind::KwLong:
            t.kind = TypeRef::Kind::Long;
            break;
        case TokenKind::KwExtInteger64:
            t.kind = TypeRef::Kind::Integer64;
            break;
        case TokenKind::KwSingle:
            t.kind = TypeRef::Kind::Single;
            break;
        case TokenKind::KwDouble:
            t.kind = TypeRef::Kind::Double;
            break;
        case TokenKind::KwExtFloat:
            t.kind = TypeRef::Kind::Float;
            break;
        case TokenKind::KwString:
            t.kind = TypeRef::Kind::String;
            break;
        case TokenKind::KwExtByte:
            t.kind = TypeRef::Kind::Byte;
            break;
        case TokenKind::KwExtOffset:
            t.kind = TypeRef::Kind::Offset;
            break;
        case TokenKind::KwExtMem:
            t.kind = TypeRef::Kind::Mem;
            break;
        default:
            if (std::string resolved = ResolveUserType(token); !resolved.empty()) {
                t.kind = TypeRef::Kind::UserType;
                t.userTypeName = std::move(resolved);
            } else {
                return false;
            }
            break;
        }

        out = std::move(t);
        return true;
    }

    inline bool SemanticAnalyzer::TryResolveLenMemberType(const Expr &expr, TypeRef &out) {
        if (auto *var = dynamic_cast<const VariableExpr *>(&expr)) {
            // If a variable with this name exists, this is a runtime member access.
            if (symbols.Lookup(var->name) || (symbols.RootScope() && symbols.RootScope()->LookupLocal(var->name))) {
                return false;
            }
            if (TryResolveLenTypeToken(var->name, out)) {
                if (out.kind != TypeRef::Kind::UserType) {
                    sink.Error("Member access on builtin type", var->location);
                    out = TypeRef{};
                }
                return true;
            }
            return false;
        }

        if (auto *member = dynamic_cast<const MemberExpr *>(&expr)) {
            if (!TryResolveLenMemberType(*member->object, out)) {
                return false;
            }
            if (out.kind == TypeRef::Kind::Unknown) {
                return true;
            }
            if (out.kind != TypeRef::Kind::UserType) {
                sink.Error("Member access on non-UDT type", member->location);
                out = TypeRef{};
                return true;
            }
            const UserTypeInfo *userType = types.FindUserType(out.userTypeName);
            if (!userType) {
                sink.Error("Unknown type", member->location);
                out = TypeRef{};
                return true;
            }
            const UserTypeField *field = userType->FindField(member->member);
            if (!field) {
                sink.Error("Unknown TYPE field " + member->member, member->location);
                out = TypeRef{};
                return true;
            }
            out = *field->type;
            return true;
        }

        return false;
    }

    inline void SemanticAnalyzer::AnalyzeIndex(IndexExpr &idx) {
        if (idx.object) {
            // A dotted identifier followed by parentheses in an expression may be a call to
            // a SUB/FUNCTION whose name contains dots (e.g. JPEG.Y(R, G, B)).
            // Disambiguate before analyzing the object as a UDT member access.
            if (auto *member = dynamic_cast<MemberExpr *>(idx.object.get())) {
                if (auto *baseVar = dynamic_cast<VariableExpr *>(member->object.get())) {
                    std::string dotted = baseVar->name + "." + member->member;
                    std::string upper = QBX::String::ToUpper(dotted);
                    if (symbols.LookupSubOrFunction(upper)) {
                        CallExpr call;
                        call.location = idx.location;
                        call.name = upper;
                        call.args = std::move(idx.indices);
                        AnalyzeCall(call);
                        idx.isDottedCall = true;
                        idx.dottedCallName = std::move(dotted);
                        idx.type = call.type;
                        idx.indices = std::move(call.args);
                        return;
                    }
                }
            }

            AnalyzeExpr(*idx.object);
            for (ExprPtr &expr : idx.indices) {
                if (expr) {
                    AnalyzeExpr(*expr);
                }
            }

            if (!idx.object->type) {
                return;
            }
            if (idx.object->type->IsArray() && idx.object->type->elementType) {
                if (!idx.indices.empty() && !idx.object->type->dimensions.empty() && idx.indices.size() != idx.object->type->dimensions.size()) {
                    sink.Error("Incorrect number of arguments", idx.location);
                }
                if (!idx.indices.empty()) {
                    if (auto *varObj = dynamic_cast<const VariableExpr *>(idx.object.get())) {
                        auto it = activeRoutineArrayParams.find(QBX::String::ToUpper(varObj->name));
                        if (it != activeRoutineArrayParams.end()) {
                            RecordArrayParamUsage({currentRoutineName, it->first}, static_cast<int32_t>(idx.indices.size()), idx.location);
                        }
                    }
                }
                idx.type = idx.object->type->elementType;
            } else {
                idx.type = idx.object->type;
            }
            return;
        }

        for (ExprPtr &expr : idx.indices) {
            if (expr) {
                AnalyzeExpr(*expr);
            }
        }
        if (const Symbol *symbol = LookupArray(idx.name)) {
            idx.name = symbol->name; // suffixed alias -> declared array
            if (symbol->type && symbol->type->IsArray() && symbol->type->elementType) {
                if (!idx.indices.empty() && !symbol->type->dimensions.empty() && idx.indices.size() != symbol->type->dimensions.size()) {
                    sink.Error("Incorrect number of arguments", idx.location);
                }
                if (!idx.indices.empty()) {
                    auto it = activeRoutineArrayParams.find(QBX::String::ToUpper(symbol->name));
                    if (it != activeRoutineArrayParams.end()) {
                        RecordArrayParamUsage({currentRoutineName, it->first}, static_cast<int32_t>(idx.indices.size()), idx.location);
                    }
                }
                idx.type = symbol->type->elementType;
            } else {
                idx.type = symbol->type;
            }
            return;
        }

        if (requireExplicitArrays) {
            sink.Error("Array must be declared (OPTION _EXPLICITARRAY)", idx.location);
            idx.type = BuiltinType::Single();
            return;
        }

        TypeRef implicitElem = *ResolveDefaultType(idx.name);
        auto elemType = types.Intern(implicitElem);
        std::vector<TypeRef::Dimension> dims;
        dims.push_back(TypeRef::Dimension{optionBase, 10});
        bool implicitDynamic = ArraysDynamicAt(idx.location);
        auto arrayType = types.MakeArray(elemType, std::move(dims), implicitDynamic);
        Symbol implicit(SymbolKind::Array, idx.name, arrayType, idx.location);
        implicit.isDynamic = implicitDynamic;
        implicit.isStatic = !implicitDynamic;
        implicit.isImplicit = true;
        symbols.Declare(std::move(implicit));
        idx.type = elemType;
    }

    inline void SemanticAnalyzer::AnalyzeMember(MemberExpr &mem) {
        // A dotted identifier that matches a variable (e.g. the return variable of a
        // dotted FUNCTION or a multi-part dotted scalar variable) is not a UDT member access.
        // We must resolve this BEFORE calling AnalyzeExpr(*mem.object) to avoid implicitly
        // declaring the base name as a scalar variable, which breaks OPTION _EXPLICIT and ERASE.
        std::string fullDottedName = "." + mem.member;
        Expr *currentExpr = mem.object.get();
        while (auto *m = dynamic_cast<MemberExpr *>(currentExpr)) {
            fullDottedName = "." + m->member + fullDottedName;
            currentExpr = m->object.get();
        }
        if (auto *baseVar = dynamic_cast<VariableExpr *>(currentExpr)) {
            if (currentExpr == mem.object.get()) {
                std::string baseUpper = QBX::String::ToUpper(baseVar->name);
                if (const EnumInfo *enumInfo = types.FindEnum(baseUpper)) {
                    const EnumMemberInfo *mInfo = enumInfo->FindMember(mem.member);
                    if (!mInfo) {
                        sink.Error("Unknown member '" + mem.member + "' in enum '" + enumInfo->name + "'", mem.location);
                    }
                    mem.type = enumInfo->underlyingType;
                    return;
                }
            }
            std::string possibleFullName = baseVar->name + fullDottedName;
            std::string upper = QBX::String::ToUpper(possibleFullName);
            if (Symbol *sym = symbols.Lookup(upper, SymbolKind::Variable)) {
                mem.type = sym->type;
                return;
            }
            if (Symbol *sym = symbols.Lookup(upper, SymbolKind::Array)) {
                mem.type = sym->type;
                return;
            }

            // Not a declared dotted variable. Is the base a User Type?
            Symbol *baseSym = symbols.Lookup(baseVar->name);
            bool isBaseUserType = false;
            if (baseSym && baseSym->type) {
                std::shared_ptr<TypeRef> baseType = baseSym->type;
                if (baseType->IsArray() && baseType->elementType) {
                    baseType = baseType->elementType;
                }
                if (baseType->IsUserType() || baseType->kind == TypeRef::Kind::Mem) {
                    isBaseUserType = true;
                }
            }

            if (!isBaseUserType) {
                // Base is either unknown or not a User Type (e.g. it's a known SINGLE).
                // Therefore, this cannot be a UDT member access. It must be a new implicit dotted variable.
                if (requireExplicitVariables) {
                    sink.Error("Variable '" + possibleFullName + "' must be declared (OPTION _EXPLICIT)", mem.location);
                    mem.type = BuiltinType::Single();
                    return;
                }
                TypeRef implicitType = *ResolveDefaultType(possibleFullName);
                auto implicitShared = std::make_shared<TypeRef>(implicitType);
                Symbol implicit(SymbolKind::Variable, possibleFullName, implicitShared, mem.location);
                symbols.Declare(std::move(implicit));
                mem.type = implicitShared;
                return;
            }
        }

        if (mem.object) {
            AnalyzeExpr(*mem.object);
        }
        if (!mem.object || !mem.object->type) {
            return;
        }

        std::shared_ptr<TypeRef> objectType = mem.object->type;
        if (objectType->IsArray() && objectType->elementType) {
            objectType = objectType->elementType;
        }

        // Handle _MEM type member access: .SIZE, .ELEMENTSIZE, .OFFSET, .TYPE, .IMAGE, .SOUND
        if (objectType->kind == TypeRef::Kind::Mem) {
            std::string upper = QBX::String::ToUpper(mem.member);
            if (upper == Keyword::K_SIZE || upper == Keyword::K_ELEMENTSIZE) {
                mem.member = (upper == Keyword::K_SIZE) ? "size" : "elementsize";
                mem.type = BuiltinType::MakeBuiltin(TypeRef::Kind::Integer64);
            } else if (upper == Keyword::K_OFFSET) {
                mem.member = "offset";
                mem.type = BuiltinType::MakeBuiltin(TypeRef::Kind::UnsignedInteger64);
            } else if (upper == KeywordName(TokenKind::KwType)) {
                mem.member = "type";
                mem.type = BuiltinType::MakeBuiltin(TypeRef::Kind::Long);
            } else if (upper == Keyword::K_IMAGE) {
                mem.member = "image";
                mem.type = BuiltinType::MakeBuiltin(TypeRef::Kind::Integer64);
            } else if (upper == Keyword::K_SOUND) {
                mem.member = "sound";
                mem.type = BuiltinType::MakeBuiltin(TypeRef::Kind::Integer64);
            } else {
                sink.Error("Unknown _MEM field: " + mem.member, mem.location);
                mem.type = BuiltinType::MakeBuiltin(TypeRef::Kind::Long);
            }
            return;
        }

        if (!objectType->IsUserType()) {
            sink.Error("Member access on non-UDT value", mem.location);
            return;
        }
        std::string resolvedType = ResolveUserType(objectType->userTypeName);
        const UserTypeInfo *userType = resolvedType.empty() ? nullptr : types.FindUserType(resolvedType);
        if (!userType) {
            sink.Error("Unknown type", mem.location);
            return;
        }
        if (const UserTypeField *field = userType->FindField(mem.member)) {
            mem.member = field->name; // normalize to declared case
            mem.type = field->type;
        } else {
            sink.Error("Unknown TYPE field " + mem.member, mem.location);
        }
    }

    inline bool SemanticAnalyzer::EvalConstExpr(const Expr &expr, ConstValue &out) {
        std::vector<std::string> stack;
        return EvalConstExpr(expr, out, stack);
    }

    inline bool SemanticAnalyzer::EvalConstExpr(const Expr &expr, ConstValue &out, std::vector<std::string> &stack) {
        if (auto *lit = dynamic_cast<const IntLiteralExpr *>(&expr)) {
            out = ConstValue{};
            out.intValue = lit->value;
            out.uintValue = static_cast<uint64_t>(lit->value);

            if (lit->rawText.size() > 2 && lit->rawText[0] == '&') {
                char basePrefix = QBX::String::ToUpper(lit->rawText[1]);
                int base = 10;
                int bitsPerDigit = 0;
                if (basePrefix == 'H') {
                    base = 16;
                    bitsPerDigit = 4;
                } else if (basePrefix == 'O') {
                    base = 8;
                    bitsPerDigit = 3;
                } else if (basePrefix == 'B') {
                    base = 2;
                    bitsPerDigit = 1;
                }

                if (base != 10) {
                    uint64_t raw = 0;
                    try {
                        raw = std::stoull(lit->rawText.substr(2), nullptr, base);
                    } catch (...) {
                        raw = 0;
                    }

                    int bitWidth = static_cast<int>((lit->rawText.size() - 2) * bitsPerDigit);
                    if (bitWidth > 0 && bitWidth < 64) {
                        uint64_t mask = (uint64_t{1} << bitWidth) - 1;
                        raw &= mask;
                        uint64_t signBit = uint64_t{1} << (bitWidth - 1);
                        if ((raw & signBit) != 0) {
                            raw |= ~mask;
                        }
                    }
                    out.intValue = static_cast<int64_t>(raw);
                    out.uintValue = raw;
                }
            }

            // Apply type suffix semantics for sign extension and detect unsigned types
            if (!lit->numericSuffix.empty()) {
                if (lit->numericSuffix == "~%&" || lit->numericSuffix == "~~%&") {
                    // Unsigned _OFFSET
                    out.isUnsigned = true;
                    uintptr_t uv = static_cast<uintptr_t>(out.intValue);
                    out.uintValue = static_cast<uint64_t>(uv);
                    out.intValue = static_cast<int64_t>(uv);
                } else if (lit->numericSuffix == "~%%" || lit->numericSuffix == "~~%%") {
                    // Unsigned byte
                    out.isUnsigned = (lit->numericSuffix == "~~%%");
                    out.intValue = static_cast<int64_t>(static_cast<uint8_t>(out.intValue));
                    out.uintValue = static_cast<uint8_t>(out.intValue);
                } else if (lit->numericSuffix == "~%" || lit->numericSuffix == "~~%") {
                    // Unsigned integer
                    out.isUnsigned = (lit->numericSuffix == "~~%");
                    out.intValue = static_cast<int64_t>(static_cast<uint16_t>(out.intValue));
                    out.uintValue = static_cast<uint16_t>(out.intValue);
                } else if (lit->numericSuffix == "~&" || lit->numericSuffix == "~~&") {
                    // Unsigned long
                    out.isUnsigned = (lit->numericSuffix == "~~&");
                    out.intValue = static_cast<int64_t>(static_cast<uint32_t>(out.intValue));
                    out.uintValue = static_cast<uint32_t>(out.intValue);
                } else if (lit->numericSuffix == "&&") {
                    // _INTEGER64 (signed): keep the full int64 bit pattern as-is
                    out.isUnsigned = false;
                    out.intValue = lit->value;
                    out.uintValue = static_cast<uint64_t>(out.intValue);
                } else if (lit->numericSuffix == "~&&" || lit->numericSuffix == "~~~&&") {
                    // Unsigned 64-bit
                    out.isUnsigned = true;
                    out.uintValue = static_cast<uint64_t>(out.intValue);
                    out.intValue = static_cast<int64_t>(out.uintValue);
                } else if (lit->numericSuffix == "%&") {
                    // _OFFSET (signed)
                    intptr_t sv = static_cast<intptr_t>(out.intValue);
                    out.intValue = static_cast<int64_t>(sv);
                    out.uintValue = static_cast<uint64_t>(static_cast<uintptr_t>(sv));
                } else if (lit->numericSuffix[0] == '%') {
                    // Integer (16-bit): sign-extend from 16 bits
                    int16_t val16 = static_cast<int16_t>(lit->value & 0xFFFF);
                    out.intValue = static_cast<int64_t>(val16);
                } else if (lit->numericSuffix[0] == '&') {
                    // Long (32-bit): sign-extend from 32 bits
                    int32_t val32 = static_cast<int32_t>(lit->value & 0xFFFFFFFF);
                    out.intValue = static_cast<int64_t>(val32);
                }
            }
            return true;
        }
        if (auto *lit = dynamic_cast<const FloatLiteralExpr *>(&expr)) {
            out = ConstValue{};
            out.isFloat = true;
            out.floatValue = lit->value;
            out.intValue = static_cast<int64_t>(lit->value);
            return true;
        }
        if (auto *lit = dynamic_cast<const StringLiteralExpr *>(&expr)) {
            out = ConstValue{};
            out.isString = true;
            out.stringValue = lit->value;
            return true;
        }
        if (auto *mem = dynamic_cast<const MemberExpr *>(&expr)) {
            if (auto *baseVar = dynamic_cast<const VariableExpr *>(mem->object.get())) {
                std::string baseUpper = QBX::String::ToUpper(baseVar->name);
                if (const EnumInfo *enumInfo = types.FindEnum(baseUpper)) {
                    if (const EnumMemberInfo *mInfo = enumInfo->FindMember(mem->member)) {
                        out = ConstValue{};
                        out.intValue = mInfo->value;
                        out.uintValue = mInfo->uintValue;
                        out.isUnsigned = mInfo->isUnsigned;
                        out.isFloat = false;
                        out.isString = false;
                        return true;
                    }
                }
            }
            return false;
        }
        if (auto *var = dynamic_cast<const VariableExpr *>(&expr)) {
            if (var->builtinId == BuiltinId::KeepBackground) {
                out = ConstValue{};
                out.intValue = 1;
                return true;
            }
            if (var->builtinId == BuiltinId::OnlyBackground) {
                out = ConstValue{};
                out.intValue = 2;
                return true;
            }
            if (var->builtinId == BuiltinId::FillBackground) {
                out = ConstValue{};
                out.intValue = 3;
                return true;
            }
            if (var->builtinId == BuiltinId::Pi) {
                out = ConstValue{};
                out.isFloat = true;
                out.floatValue = QBX::Math::Pi<double>();
                out.intValue = static_cast<int64_t>(out.floatValue);
                return true;
            }

            Symbol *symbol = symbols.Lookup(var->name, SymbolKind::Constant);
            if (!symbol) {
                std::string baseName(StripTypeSuffix(var->name));
                symbol = symbols.Lookup(baseName, SymbolKind::Constant);
                if (!symbol) {
                    for (std::string_view suffix : kQbLookupSuffixes) {
                        std::string candidate = baseName + std::string(suffix);
                        symbol = symbols.Lookup(candidate, SymbolKind::Constant);
                        if (symbol) {
                            break;
                        }
                    }
                }
            }
            if (!symbol || symbol->kind != SymbolKind::Constant) {
                return false;
            }
            if (std::find(stack.begin(), stack.end(), symbol->name) != stack.end()) {
                return false;
            }
            out = ConstValue{};
            if (symbol->constIsStr) {
                out.isString = true;
                out.stringValue = symbol->constStr;
            } else if (symbol->constIsFloat) {
                out.isFloat = true;
                out.floatValue = symbol->constFloat;
                out.intValue = static_cast<int64_t>(symbol->constFloat);
            } else if (symbol->constIsUnsigned) {
                out.isUnsigned = true;
                out.uintValue = symbol->constUint;
                out.intValue = static_cast<int64_t>(symbol->constUint);
            } else {
                out.intValue = symbol->constInt;
                out.uintValue = static_cast<uint64_t>(symbol->constInt);
            }
            return true;
        }
        if (auto *call = dynamic_cast<const CallExpr *>(&expr)) {
            std::vector<ConstValue> args;
            args.reserve(call->args.size());
            for (const ExprPtr &arg : call->args) {
                if (!arg) {
                    return false;
                }
                ConstValue value;
                if (!EvalConstExpr(*arg, value, stack)) {
                    return false;
                }
                args.push_back(std::move(value));
            }

            auto asFloat = [](const ConstValue &v) -> long double {
                if (v.isString) {
                    return 0.0L;
                }
                if (v.isFloat) {
                    return v.floatValue;
                }
                if (v.isUnsigned) {
                    return static_cast<long double>(v.uintValue);
                }
                return static_cast<long double>(v.intValue);
            };

            auto asInt = [](const ConstValue &v) -> int64_t {
                if (v.isString) {
                    return 0;
                }
                if (v.isFloat) {
                    return static_cast<int64_t>(v.floatValue);
                }
                if (v.isUnsigned) {
                    return static_cast<int64_t>(v.uintValue);
                }
                return v.intValue;
            };

            auto needArgs = [&](size_t count) { return args.size() == count; };

            auto makeFloat = [&](long double value) {
                out = ConstValue{};
                out.isFloat = true;
                out.floatValue = value;
                out.intValue = static_cast<int64_t>(value);
                return true;
            };

            auto makeInt = [&](int64_t value) {
                out = ConstValue{};
                out.intValue = value;
                return true;
            };

            auto makeString = [&](std::string value) {
                out = ConstValue{};
                out.isString = true;
                out.stringValue = std::move(value);
                return true;
            };

            if (call->builtinId == BuiltinId::KeepBackground) {
                return makeInt(1);
            }
            if (call->builtinId == BuiltinId::OnlyBackground) {
                return makeInt(2);
            }
            if (call->builtinId == BuiltinId::FillBackground) {
                return makeInt(3);
            }
            if (call->builtinId == BuiltinId::Pi) {
                if (args.empty()) {
                    return makeFloat(QBX::Math::Pi<double>());
                }
                if (needArgs(1)) {
                    return makeFloat(QBX::Math::Pi<double>(static_cast<double>(asFloat(args[0]))));
                }
                return false;
            }
            if (call->builtinId == BuiltinId::ACos && needArgs(1)) {
                const double v = static_cast<double>(asFloat(args[0]));
                if (std::fabs(v) > 1.0) {
                    return false;
                }
                return makeFloat(QBX::Math::ACos(v));
            }
            if (call->builtinId == BuiltinId::ASin && needArgs(1)) {
                const double v = static_cast<double>(asFloat(args[0]));
                if (std::fabs(v) > 1.0) {
                    return false;
                }
                return makeFloat(QBX::Math::ASin(v));
            }
            if (call->builtinId == BuiltinId::ArcSec && needArgs(1)) {
                const double v = static_cast<double>(asFloat(args[0]));
                if (std::fabs(v) < 1.0) {
                    return false;
                }
                return makeFloat(QBX::Math::ArcSec(v));
            }
            if (call->builtinId == BuiltinId::ArcCot && needArgs(1))
                return makeFloat(QBX::Math::ArcCot(static_cast<double>(asFloat(args[0]))));
            if (call->builtinId == BuiltinId::ArcCsc && needArgs(1)) {
                const double v = static_cast<double>(asFloat(args[0]));
                if (std::fabs(v) < 1.0) {
                    return false;
                }
                return makeFloat(QBX::Math::ArcCsc(v));
            }
            if (call->builtinId == BuiltinId::Sech && needArgs(1))
                return makeFloat(QBX::Math::Sech(static_cast<double>(asFloat(args[0]))));
            if (call->builtinId == BuiltinId::Sinh && needArgs(1))
                return makeFloat(QBX::Math::Sinh(static_cast<double>(asFloat(args[0]))));
            if (call->builtinId == BuiltinId::Tanh && needArgs(1))
                return makeFloat(QBX::Math::Tanh(static_cast<double>(asFloat(args[0]))));
            if (call->builtinId == BuiltinId::Csch && needArgs(1))
                return makeFloat(QBX::Math::Csch(static_cast<double>(asFloat(args[0]))));
            if (call->builtinId == BuiltinId::Coth && needArgs(1))
                return makeFloat(QBX::Math::Coth(static_cast<double>(asFloat(args[0]))));
            if (call->builtinId == BuiltinId::Cos && needArgs(1))
                return makeFloat(QBX::Math::Cos(static_cast<double>(asFloat(args[0]))));
            if (call->builtinId == BuiltinId::Sin && needArgs(1))
                return makeFloat(QBX::Math::Sin(static_cast<double>(asFloat(args[0]))));
            if (call->builtinId == BuiltinId::Tan && needArgs(1))
                return makeFloat(QBX::Math::Tan(static_cast<double>(asFloat(args[0]))));
            if (call->builtinId == BuiltinId::Log && needArgs(1)) {
                const double v = static_cast<double>(asFloat(args[0]));
                if (v <= 0.0) {
                    return false;
                }
                return makeFloat(QBX::Math::Log(v));
            }
            if (call->builtinId == BuiltinId::Exp && needArgs(1)) {
                const double v = static_cast<double>(asFloat(args[0]));
                if (v > 700.0) {
                    return false;
                }
                return makeFloat(QBX::Math::Exp(v));
            }
            if (call->builtinId == BuiltinId::Atn && needArgs(1))
                return makeFloat(QBX::Math::Atn(static_cast<double>(asFloat(args[0]))));
            if (call->builtinId == BuiltinId::D2R && needArgs(1))
                return makeFloat(QBX::Math::DegreesToRadians(static_cast<double>(asFloat(args[0]))));
            if (call->builtinId == BuiltinId::D2G && needArgs(1))
                return makeFloat(QBX::Math::DegreesToGradians(static_cast<double>(asFloat(args[0]))));
            if (call->builtinId == BuiltinId::R2D && needArgs(1))
                return makeFloat(QBX::Math::RadiansToDegrees(static_cast<double>(asFloat(args[0]))));
            if (call->builtinId == BuiltinId::R2G && needArgs(1))
                return makeFloat(QBX::Math::RadiansToGradians(static_cast<double>(asFloat(args[0]))));
            if (call->builtinId == BuiltinId::G2D && needArgs(1))
                return makeFloat(QBX::Math::GradiansToDegrees(static_cast<double>(asFloat(args[0]))));
            if (call->builtinId == BuiltinId::G2R && needArgs(1))
                return makeFloat(QBX::Math::GradiansToRadians(static_cast<double>(asFloat(args[0]))));
            if (call->builtinId == BuiltinId::Sec && needArgs(1))
                return makeFloat(QBX::Math::Sec(static_cast<double>(asFloat(args[0]))));
            if (call->builtinId == BuiltinId::Csc && needArgs(1))
                return makeFloat(QBX::Math::Csc(static_cast<double>(asFloat(args[0]))));
            if (call->builtinId == BuiltinId::Cot && needArgs(1))
                return makeFloat(QBX::Math::Cot(static_cast<double>(asFloat(args[0]))));
            if (call->builtinId == BuiltinId::Sqrt && needArgs(1)) {
                const double v = static_cast<double>(asFloat(args[0]));
                if (v < 0.0) {
                    return false;
                }
                return makeFloat(QBX::Math::Sqrt(v));
            }
            if (call->builtinId == BuiltinId::Abs && needArgs(1)) {
                if (args[0].isFloat)
                    return makeFloat(QBX::Math::Abs(static_cast<double>(args[0].floatValue)));
                return makeInt(args[0].intValue < 0 ? -args[0].intValue : args[0].intValue);
            }
            if (call->builtinId == BuiltinId::Sgn && needArgs(1)) {
                return makeInt(QBX::Math::Sgn(static_cast<double>(asFloat(args[0]))));
            }
            // Type conversion functions for const evaluation
            if (call->builtinId == BuiltinId::CInt && needArgs(1)) {
                // Convert to INTEGER (16-bit signed) using banker's rounding.
                return makeInt(static_cast<int64_t>(QBX::Math::CInt(asFloat(args[0]))));
            }
            if (call->builtinId == BuiltinId::CLng && needArgs(1)) {
                // Convert to LONG (32-bit signed) using banker's rounding.
                return makeInt(static_cast<int64_t>(QBX::Math::CLng(asFloat(args[0]))));
            }
            if (call->builtinId == BuiltinId::CSng && needArgs(1)) {
                // Convert to SINGLE (32-bit float)
                return makeFloat(static_cast<float>(asFloat(args[0])));
            }
            if (call->builtinId == BuiltinId::CDbl && needArgs(1)) {
                // Convert to DOUBLE (64-bit float)
                return makeFloat(static_cast<double>(asFloat(args[0])));
            }
            if (call->builtinId == BuiltinId::Int && needArgs(1))
                return makeFloat(QBX::Math::Int(static_cast<double>(asFloat(args[0]))));
            if (call->builtinId == BuiltinId::Fix && needArgs(1))
                return makeFloat(QBX::Math::Fix(static_cast<double>(asFloat(args[0]))));
            if (call->builtinId == BuiltinId::Round && needArgs(1))
                return makeFloat(QBX::Math::Round(static_cast<double>(asFloat(args[0]))));
            if (call->builtinId == BuiltinId::Ceil && needArgs(1))
                return makeFloat(QBX::Math::Ceil(static_cast<double>(asFloat(args[0]))));

            if (call->builtinId == BuiltinId::Chr && needArgs(1)) {
                return makeString(QBX::Const::String::Chr(static_cast<int32_t>(asInt(args[0]))));
            }
            if (call->builtinId == BuiltinId::Asc && needArgs(1) && args[0].isString && !args[0].stringValue.empty()) {
                return makeInt(QBX::Const::String::Asc(args[0].stringValue, 1));
            }

            if (call->builtinId == BuiltinId::Rgb32) {
                int64_t r = 0;
                int64_t g = 0;
                int64_t b = 0;
                int64_t a = 255;
                if (needArgs(1)) {
                    r = g = b = asInt(args[0]) & 0xFF;
                } else if (needArgs(2)) {
                    r = g = b = asInt(args[0]) & 0xFF;
                    a = asInt(args[1]) & 0xFF;
                } else if (needArgs(3)) {
                    r = asInt(args[0]) & 0xFF;
                    g = asInt(args[1]) & 0xFF;
                    b = asInt(args[2]) & 0xFF;
                } else if (needArgs(4)) {
                    r = asInt(args[0]) & 0xFF;
                    g = asInt(args[1]) & 0xFF;
                    b = asInt(args[2]) & 0xFF;
                    a = asInt(args[3]) & 0xFF;
                } else {
                    return false;
                }
                return makeInt(QBX::Const::Graphics::RGB(static_cast<int32_t>(r), static_cast<int32_t>(g), static_cast<int32_t>(b), static_cast<int32_t>(a)));
            }
            if (call->builtinId == BuiltinId::Rgba32 && needArgs(4)) {
                int64_t r = asInt(args[0]) & 0xFF;
                int64_t g = asInt(args[1]) & 0xFF;
                int64_t b = asInt(args[2]) & 0xFF;
                int64_t a = asInt(args[3]) & 0xFF;
                return makeInt(QBX::Const::Graphics::RGB(static_cast<int32_t>(r), static_cast<int32_t>(g), static_cast<int32_t>(b), static_cast<int32_t>(a)));
            }
            if (call->builtinId == BuiltinId::Rgb) {
                if (needArgs(3)) {
                    int64_t r = asInt(args[0]) & 0xFF;
                    int64_t g = asInt(args[1]) & 0xFF;
                    int64_t b = asInt(args[2]) & 0xFF;
                    return makeInt(QBX::Const::Graphics::RGB(static_cast<int32_t>(r), static_cast<int32_t>(g), static_cast<int32_t>(b), 255));
                }
                if (needArgs(4)) {
                    // _RGB with an image handle cannot be resolved at compile time because
                    // the palette/color depth of the target image is not known.
                    return makeInt(0);
                }
            }
            if (call->builtinId == BuiltinId::Rgba) {
                if (needArgs(4)) {
                    int64_t r = asInt(args[0]) & 0xFF;
                    int64_t g = asInt(args[1]) & 0xFF;
                    int64_t b = asInt(args[2]) & 0xFF;
                    int64_t a = asInt(args[3]) & 0xFF;
                    return makeInt(
                        QBX::Const::Graphics::RGB(static_cast<int32_t>(r), static_cast<int32_t>(g), static_cast<int32_t>(b), static_cast<int32_t>(a)));
                }
                if (needArgs(5)) {
                    // _RGBA with an image handle cannot be resolved at compile time.
                    return makeInt(0);
                }
            }
            if (call->builtinId == BuiltinId::Red32 && needArgs(1))
                return makeInt(QBX::Const::Graphics::Red(static_cast<uint32_t>(asInt(args[0]))));
            if (call->builtinId == BuiltinId::Green32 && needArgs(1))
                return makeInt(QBX::Const::Graphics::Green(static_cast<uint32_t>(asInt(args[0]))));
            if (call->builtinId == BuiltinId::Blue32 && needArgs(1))
                return makeInt(QBX::Const::Graphics::Blue(static_cast<uint32_t>(asInt(args[0]))));
            if (call->builtinId == BuiltinId::Alpha32 && needArgs(1))
                return makeInt(QBX::Const::Graphics::Alpha(static_cast<uint32_t>(asInt(args[0]))));
            if (call->builtinId == BuiltinId::Red && needArgs(2))
                return makeInt(QBX::Const::Graphics::Red(static_cast<int32_t>(asInt(args[0])), static_cast<int32_t>(asInt(args[1]))));
            if (call->builtinId == BuiltinId::Green && needArgs(2))
                return makeInt(QBX::Const::Graphics::Green(static_cast<int32_t>(asInt(args[0])), static_cast<int32_t>(asInt(args[1]))));
            if (call->builtinId == BuiltinId::Blue && needArgs(2))
                return makeInt(QBX::Const::Graphics::Blue(static_cast<int32_t>(asInt(args[0])), static_cast<int32_t>(asInt(args[1]))));
            if (call->builtinId == BuiltinId::Alpha && needArgs(2))
                return makeInt(QBX::Const::Graphics::Alpha(static_cast<int32_t>(asInt(args[0])), static_cast<int32_t>(asInt(args[1]))));
            if (call->builtinId == BuiltinId::Shl && needArgs(2)) {
                if (args[0].isString || args[1].isString) {
                    return false;
                }
                if (args[0].isUnsigned) {
                    out = ConstValue{};
                    out.isUnsigned = true;
                    out.uintValue = QBX::Math::Shl(static_cast<uint64_t>(asInt(args[0])), asInt(args[1]));
                    out.intValue = static_cast<int64_t>(out.uintValue);
                    return true;
                }
                return makeInt(QBX::Math::Shl(asInt(args[0]), asInt(args[1])));
            }
            if (call->builtinId == BuiltinId::Shr && needArgs(2)) {
                if (args[0].isString || args[1].isString) {
                    return false;
                }
                if (args[0].isUnsigned) {
                    out = ConstValue{};
                    out.isUnsigned = true;
                    out.uintValue = QBX::Math::Shr(static_cast<uint64_t>(asInt(args[0])), asInt(args[1]));
                    out.intValue = static_cast<int64_t>(out.uintValue);
                    return true;
                }
                return makeInt(QBX::Math::Shr(asInt(args[0]), asInt(args[1])));
            }
            if (call->builtinId == BuiltinId::Rol && needArgs(2)) {
                if (args[0].isString || args[1].isString) {
                    return false;
                }
                if (args[0].isUnsigned) {
                    out = ConstValue{};
                    out.isUnsigned = true;
                    out.uintValue = QBX::Math::Rol(static_cast<uint64_t>(asInt(args[0])), asInt(args[1]));
                    out.intValue = static_cast<int64_t>(out.uintValue);
                    return true;
                }
                return makeInt(QBX::Math::Rol(asInt(args[0]), asInt(args[1])));
            }
            if (call->builtinId == BuiltinId::Ror && needArgs(2)) {
                if (args[0].isString || args[1].isString) {
                    return false;
                }
                if (args[0].isUnsigned) {
                    out = ConstValue{};
                    out.isUnsigned = true;
                    out.uintValue = QBX::Math::Ror(static_cast<uint64_t>(asInt(args[0])), asInt(args[1]));
                    out.intValue = static_cast<int64_t>(out.uintValue);
                    return true;
                }
                return makeInt(QBX::Math::Ror(asInt(args[0]), asInt(args[1])));
            }

            return false;
        }
        if (auto *unary = dynamic_cast<const UnaryExpr *>(&expr)) {
            if (!unary->operand) {
                return false;
            }
            ConstValue operand;
            if (!EvalConstExpr(*unary->operand, operand, stack) || operand.isString) {
                return false;
            }
            out = operand;
            switch (unary->op) {
            case TokenKind::Plus:
                return true;
            case TokenKind::Minus:
                if (out.isFloat) {
                    out.floatValue = -out.floatValue;
                    out.intValue = static_cast<int64_t>(out.floatValue);
                } else if (out.isUnsigned) {
                    // Negation of unsigned: preserve uintValue (2's complement)
                    out.uintValue = -out.uintValue;
                    out.intValue = static_cast<int64_t>(out.uintValue);
                } else {
                    out.intValue = -out.intValue;
                }
                return true;
            case TokenKind::KwNot:
                out.isFloat = false;
                if (out.isUnsigned) {
                    out.uintValue = QBX::OpNot(out.uintValue);
                    out.intValue = static_cast<int64_t>(out.uintValue);
                } else {
                    out.intValue = QBX::OpNot(out.intValue);
                }
                return true;
            case TokenKind::KwExtNegate:
                out.isFloat = false;
                out.intValue = QBX::OpNegate(out.intValue);
                return true;
            default:
                return false;
            }
        }
        if (auto *bin = dynamic_cast<const BinaryExpr *>(&expr)) {
            if (!bin->left || !bin->right) {
                return false;
            }
            ConstValue lhs;
            ConstValue rhs;
            if (!EvalConstExpr(*bin->left, lhs, stack) || !EvalConstExpr(*bin->right, rhs, stack)) {
                return false;
            }

            auto asFloat = [](const ConstValue &v) -> long double {
                if (v.isFloat) {
                    return v.floatValue;
                }
                return static_cast<long double>(v.isUnsigned ? v.uintValue : v.intValue);
            };

            auto asInt = [](const ConstValue &v) -> int64_t {
                if (v.isFloat) {
                    return static_cast<int64_t>(v.floatValue);
                }
                // For unsigned values, return the int representation (may be negative if > INT64_MAX)
                return v.isUnsigned ? static_cast<int64_t>(v.uintValue) : v.intValue;
            };

            auto toBool = [](const ConstValue &v) -> bool {
                if (v.isString) {
                    return !v.stringValue.empty();
                }
                if (v.isFloat) {
                    return v.floatValue != 0.0L;
                }
                if (v.isUnsigned) {
                    return v.uintValue != 0ULL;
                }
                return v.intValue != 0;
            };

            auto asUint = [](const ConstValue &v) -> uint64_t {
                if (v.isFloat) {
                    return static_cast<uint64_t>(v.floatValue);
                }
                return v.isUnsigned ? v.uintValue : static_cast<uint64_t>(v.intValue);
            };

            bool useFloat = lhs.isFloat || rhs.isFloat;
            out = ConstValue{};

            switch (bin->op) {
            case TokenKind::Plus:
                if (lhs.isString || rhs.isString) {
                    if (!lhs.isString || !rhs.isString) {
                        return false;
                    }
                    out.isString = true;
                    out.stringValue = lhs.stringValue + rhs.stringValue;
                    return true;
                }
                if (useFloat) {
                    out.isFloat = true;
                    out.floatValue = asFloat(lhs) + asFloat(rhs);
                    out.intValue = static_cast<int64_t>(out.floatValue);
                } else if (lhs.isUnsigned || rhs.isUnsigned) {
                    out.isUnsigned = true;
                    out.uintValue = asUint(lhs) + asUint(rhs);
                    out.intValue = static_cast<int64_t>(out.uintValue);
                } else {
                    out.intValue = asInt(lhs) + asInt(rhs);
                }
                return true;
            case TokenKind::Minus:
                if (lhs.isString || rhs.isString) {
                    return false;
                }
                if (useFloat) {
                    out.isFloat = true;
                    out.floatValue = asFloat(lhs) - asFloat(rhs);
                    out.intValue = static_cast<int64_t>(out.floatValue);
                } else if (lhs.isUnsigned || rhs.isUnsigned) {
                    out.isUnsigned = true;
                    out.uintValue = asUint(lhs) - asUint(rhs);
                    out.intValue = static_cast<int64_t>(out.uintValue);
                } else {
                    out.intValue = asInt(lhs) - asInt(rhs);
                }
                return true;
            case TokenKind::Star:
                if (lhs.isString || rhs.isString) {
                    return false;
                }
                if (useFloat) {
                    out.isFloat = true;
                    out.floatValue = asFloat(lhs) * asFloat(rhs);
                    out.intValue = static_cast<int64_t>(out.floatValue);
                } else if (lhs.isUnsigned || rhs.isUnsigned) {
                    out.isUnsigned = true;
                    out.uintValue = asUint(lhs) * asUint(rhs);
                    out.intValue = static_cast<int64_t>(out.uintValue);
                } else {
                    out.intValue = asInt(lhs) * asInt(rhs);
                }
                return true;
            case TokenKind::Slash:
                if (lhs.isString || rhs.isString) {
                    return false;
                }
                if (asFloat(rhs) == 0.0) {
                    return false;
                }
                out.isFloat = true;
                out.floatValue = asFloat(lhs) / asFloat(rhs);
                out.intValue = static_cast<int64_t>(out.floatValue);
                return true;
            case TokenKind::Backslash:
                if (lhs.isString || rhs.isString) {
                    return false;
                }
                if (lhs.isUnsigned || rhs.isUnsigned) {
                    if (asUint(rhs) == 0) {
                        return false;
                    }
                    out.isUnsigned = true;
                    out.uintValue = static_cast<uint64_t>(QBX::OpIDiv(asUint(lhs), asUint(rhs)));
                    out.intValue = static_cast<int64_t>(out.uintValue);
                } else {
                    if (asInt(rhs) == 0) {
                        return false;
                    }
                    out.intValue = QBX::OpIDiv(asInt(lhs), asInt(rhs));
                }
                return true;
            case TokenKind::KwMod:
                if (lhs.isString || rhs.isString) {
                    return false;
                }
                if (lhs.isUnsigned || rhs.isUnsigned) {
                    if (asUint(rhs) == 0) {
                        return false;
                    }
                    out.isUnsigned = true;
                    out.uintValue = static_cast<uint64_t>(QBX::OpMod(asUint(lhs), asUint(rhs)));
                    out.intValue = static_cast<int64_t>(out.uintValue);
                } else {
                    if (asInt(rhs) == 0) {
                        return false;
                    }
                    out.intValue = QBX::OpMod(asInt(lhs), asInt(rhs));
                }
                return true;
            case TokenKind::Caret: {
                // Power operator: base ^ exponent
                if (lhs.isString || rhs.isString) {
                    return false;
                }
                const long double lhsF = static_cast<long double>(asFloat(lhs));
                const long double rhsF = static_cast<long double>(asFloat(rhs));
                if (lhsF == 0.0L && rhsF < 0.0L) {
                    return false;
                }
                long double result = std::pow(lhsF, rhsF);
                if (std::isnan(result) || std::isinf(result) || std::isinf(static_cast<double>(result))) {
                    return false;
                }
                if (useFloat) {
                    out.isFloat = true;
                    out.floatValue = static_cast<double>(result);
                    out.intValue = static_cast<int64_t>(result);
                } else {
                    // Integer power result
                    out.intValue = static_cast<int64_t>(result);
                    out.uintValue = static_cast<uint64_t>(result);
                    if (lhs.isUnsigned || rhs.isUnsigned) {
                        out.isUnsigned = true;
                    }
                }
                return true;
            }
            case TokenKind::Eq:
            case TokenKind::NotEq:
            case TokenKind::Lt:
            case TokenKind::LtEq:
            case TokenKind::Gt:
            case TokenKind::GtEq: {
                bool cond = false;
                if (lhs.isString || rhs.isString) {
                    if (!lhs.isString || !rhs.isString) {
                        return false;
                    }
                    if (bin->op == TokenKind::Eq)
                        cond = lhs.stringValue == rhs.stringValue;
                    if (bin->op == TokenKind::NotEq)
                        cond = lhs.stringValue != rhs.stringValue;
                    if (bin->op == TokenKind::Lt)
                        cond = lhs.stringValue < rhs.stringValue;
                    if (bin->op == TokenKind::LtEq)
                        cond = lhs.stringValue <= rhs.stringValue;
                    if (bin->op == TokenKind::Gt)
                        cond = lhs.stringValue > rhs.stringValue;
                    if (bin->op == TokenKind::GtEq)
                        cond = lhs.stringValue >= rhs.stringValue;
                } else if (useFloat) {
                    long double l = asFloat(lhs);
                    long double r = asFloat(rhs);
                    if (bin->op == TokenKind::Eq)
                        cond = l == r;
                    if (bin->op == TokenKind::NotEq)
                        cond = l != r;
                    if (bin->op == TokenKind::Lt)
                        cond = l < r;
                    if (bin->op == TokenKind::LtEq)
                        cond = l <= r;
                    if (bin->op == TokenKind::Gt)
                        cond = l > r;
                    if (bin->op == TokenKind::GtEq)
                        cond = l >= r;
                } else if (lhs.isUnsigned || rhs.isUnsigned) {
                    // Unsigned comparison path
                    uint64_t l = asUint(lhs);
                    uint64_t r = asUint(rhs);
                    if (bin->op == TokenKind::Eq)
                        cond = l == r;
                    if (bin->op == TokenKind::NotEq)
                        cond = l != r;
                    if (bin->op == TokenKind::Lt)
                        cond = l < r;
                    if (bin->op == TokenKind::LtEq)
                        cond = l <= r;
                    if (bin->op == TokenKind::Gt)
                        cond = l > r;
                    if (bin->op == TokenKind::GtEq)
                        cond = l >= r;
                } else {
                    // Signed comparison path
                    int64_t l = asInt(lhs);
                    int64_t r = asInt(rhs);
                    if (bin->op == TokenKind::Eq)
                        cond = l == r;
                    if (bin->op == TokenKind::NotEq)
                        cond = l != r;
                    if (bin->op == TokenKind::Lt)
                        cond = l < r;
                    if (bin->op == TokenKind::LtEq)
                        cond = l <= r;
                    if (bin->op == TokenKind::Gt)
                        cond = l > r;
                    if (bin->op == TokenKind::GtEq)
                        cond = l >= r;
                }
                out.intValue = QBX::ToQBBool(cond);
                return true;
            }
            case TokenKind::KwAnd:
                if (lhs.isUnsigned || rhs.isUnsigned) {
                    out.isUnsigned = true;
                    out.uintValue = QBX::OpAnd(asUint(lhs), asUint(rhs));
                    out.intValue = static_cast<int64_t>(out.uintValue);
                } else {
                    out.intValue = QBX::OpAnd(asInt(lhs), asInt(rhs));
                }
                return true;
            case TokenKind::KwExtAndAlso:
                out.intValue = QBX::ToQBBool(toBool(lhs) && toBool(rhs));
                return true;
            case TokenKind::KwOr:
                if (lhs.isUnsigned || rhs.isUnsigned) {
                    out.isUnsigned = true;
                    out.uintValue = QBX::OpOr(asUint(lhs), asUint(rhs));
                    out.intValue = static_cast<int64_t>(out.uintValue);
                } else {
                    out.intValue = QBX::OpOr(asInt(lhs), asInt(rhs));
                }
                return true;
            case TokenKind::KwExtOrElse:
                out.intValue = QBX::ToQBBool(toBool(lhs) || toBool(rhs));
                return true;
            case TokenKind::KwXor:
                if (lhs.isUnsigned || rhs.isUnsigned) {
                    out.isUnsigned = true;
                    out.uintValue = QBX::OpXor(asUint(lhs), asUint(rhs));
                    out.intValue = static_cast<int64_t>(out.uintValue);
                } else {
                    out.intValue = QBX::OpXor(asInt(lhs), asInt(rhs));
                }
                return true;
            case TokenKind::KwEqv:
                out.intValue = QBX::OpEqv(asInt(lhs), asInt(rhs));
                return true;
            case TokenKind::KwImp:
                out.intValue = QBX::OpImp(asInt(lhs), asInt(rhs));
                return true;
            case TokenKind::Shl:
                if (lhs.isString || rhs.isString) {
                    return false;
                }
                if (lhs.isUnsigned) {
                    out.isUnsigned = true;
                    out.uintValue = QBX::Math::Shl(asUint(lhs), asInt(rhs));
                    out.intValue = static_cast<int64_t>(out.uintValue);
                } else {
                    out.intValue = QBX::Math::Shl(asInt(lhs), asInt(rhs));
                }
                return true;
            case TokenKind::Shr:
                if (lhs.isString || rhs.isString) {
                    return false;
                }
                if (lhs.isUnsigned) {
                    out.isUnsigned = true;
                    out.uintValue = QBX::Math::Shr(asUint(lhs), asInt(rhs));
                    out.intValue = static_cast<int64_t>(out.uintValue);
                } else {
                    out.intValue = QBX::Math::Shr(asInt(lhs), asInt(rhs));
                }
                return true;
            case TokenKind::Rol:
                if (lhs.isString || rhs.isString) {
                    return false;
                }
                if (lhs.isUnsigned) {
                    out.isUnsigned = true;
                    out.uintValue = QBX::Math::Rol(asUint(lhs), asInt(rhs));
                    out.intValue = static_cast<int64_t>(out.uintValue);
                } else {
                    out.intValue = QBX::Math::Rol(asInt(lhs), asInt(rhs));
                }
                return true;
            case TokenKind::Ror:
                if (lhs.isString || rhs.isString) {
                    return false;
                }
                if (lhs.isUnsigned) {
                    out.isUnsigned = true;
                    out.uintValue = QBX::Math::Ror(asUint(lhs), asInt(rhs));
                    out.intValue = static_cast<int64_t>(out.uintValue);
                } else {
                    out.intValue = QBX::Math::Ror(asInt(lhs), asInt(rhs));
                }
                return true;
            default:
                return false;
            }
        }
        return false;
    }

    inline bool SemanticAnalyzer::ResolveFixedLength(const TypeRef &typeRef, const SourceLocation &loc, int64_t &outLength) {
        if (!typeRef.fixedLengthName.empty()) {
            Symbol *symbol = symbols.Lookup(typeRef.fixedLengthName, SymbolKind::Constant);
            if (!symbol) {
                sink.Error("Unknown constant " + typeRef.fixedLengthName, loc);
                return false;
            }
            if (symbol->constIsStr || symbol->constIsFloat) {
                sink.Error("Type length constant must be an integer", loc);
                return false;
            }
            outLength = symbol->constInt;
        } else {
            outLength = static_cast<int64_t>(typeRef.fixedLength);
        }

        if (outLength <= 0) {
            sink.Error("Type length must be greater than zero", loc);
            return false;
        }
        return true;
    }

    inline bool SemanticAnalyzer::IsPrimitiveConstType(const TypeRef &type) const {
        switch (type.kind) {
        case TypeRef::Kind::Integer:
        case TypeRef::Kind::Long:
        case TypeRef::Kind::Integer64:
        case TypeRef::Kind::Single:
        case TypeRef::Kind::Double:
        case TypeRef::Kind::Float:
        case TypeRef::Kind::String:
        case TypeRef::Kind::Byte:
        case TypeRef::Kind::UnsignedByte:
        case TypeRef::Kind::UnsignedInteger:
        case TypeRef::Kind::UnsignedLong:
        case TypeRef::Kind::UnsignedInteger64:
        case TypeRef::Kind::Offset:
        case TypeRef::Kind::UnsignedOffset:
        case TypeRef::Kind::Bit:
        case TypeRef::Kind::UnsignedBit:
            return true;
        default:
            return false;
        }
    }

    inline bool SemanticAnalyzer::IsUnsignedType(const TypeRef &type) const {
        switch (type.kind) {
        case TypeRef::Kind::UnsignedByte:
        case TypeRef::Kind::UnsignedInteger:
        case TypeRef::Kind::UnsignedLong:
        case TypeRef::Kind::UnsignedInteger64:
        case TypeRef::Kind::UnsignedOffset:
        case TypeRef::Kind::UnsignedBit:
            return true;
        default:
            return false;
        }
    }

    inline void SemanticAnalyzer::StoreConstSymbolValue(Symbol &symbol, const ConstValue &value) {
        symbol.constIsStr = value.isString;
        symbol.constIsFloat = value.isFloat && !value.isString;
        symbol.constStr = value.stringValue;
        symbol.constFloat = value.floatValue;
        symbol.constInt = value.intValue;
        // Store unsigned flag: if unsigned, use uintValue; otherwise use intValue
        symbol.constIsUnsigned = value.isUnsigned;
        symbol.constUint = value.uintValue;
    }

    inline SemanticAnalyzer::ConstValue SemanticAnalyzer::CastConstValue(const ConstValue &value, const TypeRef &target) {
        ConstValue out = value;
        if (target.IsString()) {
            out = ConstValue{};
            out.isString = true;
            if (value.isString) {
                out.stringValue = value.stringValue;
            } else if (value.isFloat) {
                out.stringValue = std::to_string(static_cast<double>(value.floatValue));
            } else if (value.isUnsigned) {
                out.stringValue = std::to_string(value.uintValue);
            } else {
                out.stringValue = std::to_string(value.intValue);
            }
            return out;
        }

        if (value.isString) {
            return ConstValue{};
        }

        if (target.kind == TypeRef::Kind::Single || target.kind == TypeRef::Kind::Double || target.kind == TypeRef::Kind::Float) {
            out.isString = false;
            out.isFloat = true;
            if (value.isFloat) {
                out.floatValue = value.floatValue;
            } else if (value.isUnsigned) {
                out.floatValue = static_cast<long double>(value.uintValue);
            } else {
                out.floatValue = static_cast<long double>(value.intValue);
            }
            out.intValue = static_cast<int64_t>(out.floatValue);
            out.uintValue = static_cast<uint64_t>(out.floatValue);
            return out;
        }

        out.isString = false;
        out.isFloat = false;
        uint64_t baseUint =
            value.isFloat ? static_cast<uint64_t>(value.floatValue) : (value.isUnsigned ? value.uintValue : static_cast<uint64_t>(value.intValue));
        int64_t baseSint = value.isFloat ? static_cast<int64_t>(value.floatValue) : (value.isUnsigned ? static_cast<int64_t>(value.uintValue) : value.intValue);

        switch (target.kind) {
        case TypeRef::Kind::Byte: {
            int8_t val = static_cast<int8_t>(baseSint);
            out.intValue = static_cast<int64_t>(val);
            out.uintValue = static_cast<uint64_t>(out.intValue);
            out.isUnsigned = false;
            break;
        }
        case TypeRef::Kind::Integer: {
            int16_t val = static_cast<int16_t>(baseSint);
            out.intValue = static_cast<int64_t>(val);
            out.uintValue = static_cast<uint64_t>(out.intValue);
            out.isUnsigned = false;
            break;
        }
        case TypeRef::Kind::Long: {
            int32_t val = static_cast<int32_t>(baseSint);
            out.intValue = static_cast<int64_t>(val);
            out.uintValue = static_cast<uint64_t>(out.intValue);
            out.isUnsigned = false;
            break;
        }
        case TypeRef::Kind::Integer64:
            out.intValue = baseSint;
            out.uintValue = static_cast<uint64_t>(baseSint);
            out.isUnsigned = false;
            break;
        case TypeRef::Kind::UnsignedByte: {
            uint8_t val = static_cast<uint8_t>(baseUint);
            out.uintValue = val;
            out.intValue = static_cast<int64_t>(val);
            out.isUnsigned = true;
            break;
        }
        case TypeRef::Kind::UnsignedInteger: {
            uint16_t val = static_cast<uint16_t>(baseUint);
            out.uintValue = val;
            out.intValue = static_cast<int64_t>(val);
            out.isUnsigned = true;
            break;
        }
        case TypeRef::Kind::UnsignedLong: {
            uint32_t val = static_cast<uint32_t>(baseUint);
            out.uintValue = val;
            out.intValue = static_cast<int64_t>(val);
            out.isUnsigned = true;
            break;
        }
        case TypeRef::Kind::UnsignedInteger64:
            out.uintValue = baseUint;
            out.intValue = static_cast<int64_t>(baseUint);
            out.isUnsigned = true;
            break;
        case TypeRef::Kind::Offset:
            out.intValue = baseSint;
            out.uintValue = static_cast<uint64_t>(baseSint);
            out.isUnsigned = false;
            break;
        case TypeRef::Kind::UnsignedOffset:
            out.uintValue = baseUint;
            out.intValue = static_cast<int64_t>(baseUint);
            out.isUnsigned = true;
            break;
        case TypeRef::Kind::Bit:
            out.intValue = baseSint & 1;
            out.uintValue = static_cast<uint64_t>(out.intValue);
            out.isUnsigned = false;
            break;
        case TypeRef::Kind::UnsignedBit: {
            uint64_t val = baseUint & 1;
            out.uintValue = val;
            out.intValue = static_cast<int64_t>(val);
            out.isUnsigned = true;
            break;
        }
        default:
            out.intValue = baseSint;
            out.uintValue = baseUint;
            out.isUnsigned = IsUnsignedType(target);
            break;
        }
        return out;
    }

    inline ExprPtr SemanticAnalyzer::Coerce(ExprPtr expr, std::shared_ptr<TypeRef> targetType, const SourceLocation &loc) {
        if (!expr || !targetType) {
            return expr;
        }
        if (!expr->type || expr->type->kind == targetType->kind) {
            return expr;
        }
        auto cast = std::make_unique<CastExpr>();
        cast->location = loc;
        cast->type = targetType;
        cast->targetType = *targetType;
        cast->inner = std::move(expr);
        return cast;
    }

    inline std::string SemanticAnalyzer::GetBaseIdentifier(const Expr &expr) const {
        if (auto *var = dynamic_cast<const VariableExpr *>(&expr)) {
            return var->name;
        }
        if (auto *idx = dynamic_cast<const IndexExpr *>(&expr)) {
            if (idx->object) {
                return GetBaseIdentifier(*idx->object);
            }
            return idx->name;
        }
        if (auto *member = dynamic_cast<const MemberExpr *>(&expr)) {
            if (member->object) {
                return GetBaseIdentifier(*member->object);
            }
        }
        return {};
    }

    inline std::string SemanticAnalyzer::ExpressionName(const Expr &expr) const {
        if (auto *var = dynamic_cast<const VariableExpr *>(&expr)) {
            return var->name;
        }
        if (auto *idx = dynamic_cast<const IndexExpr *>(&expr)) {
            if (idx->object) {
                std::string base = ExpressionName(*idx->object);
                if (!base.empty()) {
                    return base + "(...)";
                }
            }
            if (!idx->name.empty()) {
                return idx->name + "(...)";
            }
            return "array element";
        }
        if (auto *member = dynamic_cast<const MemberExpr *>(&expr)) {
            if (member->object) {
                std::string base = ExpressionName(*member->object);
                if (!base.empty()) {
                    return base + "." + member->member;
                }
            }
            return "." + member->member;
        }
        if (auto *call = dynamic_cast<const CallExpr *>(&expr)) {
            return call->name + "(...)";
        }
        return {};
    }

} // namespace QBC
