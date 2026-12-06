// QBX64 Compiler
// Copyright (c) 2026, QB64 Phoenix Edition Team

#pragma once

// Code generator — traverses the type-annotated AST and emits C++20 source
// that, when compiled, links against libqbx64.a (our Renderer-based runtime).
//
// Design notes:
//  - Output is a single std::string (or streamed to a std::ostream).
//  - Generated identifiers follow the VAR_/FUNC_/SUB_/TYPE_ prefixing scheme
//    required for BASIC's colliding namespace rules (see AGENTS.md).
//  - Per-statement runtime "library pieces" are modelled on og/qbc/language/*.hh
//    but adapted to use our Renderer runtime in src/runtime/.
//  - A #line directive is emitted before each statement so that C++ compiler
//    errors reference the original .bas source line, not the generated file.

#include "ast.hpp"
#include "builtins.hpp"
#include "diagnostics.hpp"
#include "preprocessor.hpp"
#include "symbol_table.hpp"
#include "type_system.hpp"
#include "version.hpp"
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <limits>
#include <ostream>
#include <set>
#include <sstream>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace QBC {

    namespace {
        inline std::string FormatCppFloatLiteral(long double value, TypeRef::Kind kind) {
            std::ostringstream ss;
            ss.precision(std::numeric_limits<long double>::max_digits10);
            ss << value;
            std::string text = ss.str();
            const bool hasDecimal = text.find('.') != std::string::npos || text.find_first_of("eE") != std::string::npos;
            if (!hasDecimal) {
                text += ".0";
            }

            // _FLOAT literals whose value is not exactly representable as a double,
            // or that exceed the double range, must carry the 'L' suffix so the C++
            // compiler parses them as long double and preserves their full precision.
            if (kind == TypeRef::Kind::Float) {
                const long double absValue = value < 0.0L ? -value : value;
                const long double dblMax = static_cast<long double>(std::numeric_limits<double>::max());
                const double asDouble = static_cast<double>(value);
                if (absValue > dblMax || std::isinf(asDouble) || static_cast<long double>(asDouble) != value) {
                    text += "L";
                }
            }
            return text;
        }

        inline std::filesystem::path ResolveCanonicalPath(const std::filesystem::path &path) {
            std::error_code ec;
            std::filesystem::path absPath = path.is_absolute() ? path : (std::filesystem::current_path(ec) / path);
            std::filesystem::path canPath = std::filesystem::weakly_canonical(absPath, ec);
            return (!ec && !canPath.empty()) ? canPath : absPath.lexically_normal();
        }
    } // namespace

    // Options that control code generation.
    struct CodeGenOptions {
        bool emitLineDirectives = true;  // #line N "file.bas" directives
        bool absoluteDebugPaths = false; // Emit absolute paths in #line instead of relative to main source
        bool debugMode = false;          // Emit extra runtime checks
        bool isMainModule = true;
        const PreprocessMetadata *metadata = nullptr;
    };

    class CodeGenerator {
      public:
        CodeGenerator(DiagnosticSink &sink, SymbolTable &symbols, TypeSystem &types, CodeGenOptions opts = {});

        // Generate C++ source for a translation unit and write it to 'out'.
        // Returns false if any error was emitted.
        bool Generate(const TranslationUnit &tu, std::ostream &out);

        // Extra linker flags collected from DECLARE STATIC LIBRARY declarations.
        std::vector<std::string> extraLinkerFlags;

      private:
        DiagnosticSink &sink;
        SymbolTable &symbols;
        [[maybe_unused]] TypeSystem &types;
        CodeGenOptions opts;

        int64_t tempCounter = 0;
        std::vector<std::unordered_map<std::string, std::string>> constInlineScopes;
        std::unordered_map<std::string, const SubDefStmt *> subDefs;
        std::unordered_map<std::string, const FunctionDefStmt *> functionDefs;
        std::vector<const SubDefStmt *> subStack;
        std::vector<const FunctionDefStmt *> functionStack;
        int64_t stmtIdCounter = 0;
        int64_t currentStmtId = 0;
        std::unordered_map<std::string, int64_t> errorHandlerIds;
        int64_t nextErrorHandlerId = 1;
        std::unordered_map<int32_t, std::vector<const Stmt *>> errorHandlerBlocks;
        bool inErrorHandlerThunk = false;
        bool inTimerHandlerThunk = false;
        std::vector<std::string> timerLabels;
        bool inSignalHandlerThunk = false;
        std::vector<std::string> signalLabels;
        bool inUEventHandlerThunk = false;
        std::vector<std::string> ueventLabels;
        bool inStrigHandlerThunk = false;
        std::vector<std::string> strigLabels;

        [[nodiscard]] bool InEventHandlerThunk() const {
            return inTimerHandlerThunk || inSignalHandlerThunk || inUEventHandlerThunk || inStrigHandlerThunk;
        }

        // Tracks which handler IDs came from ON LOCAL ERROR (vs plain ON ERROR).
        std::unordered_set<int64_t> localHandlerIds;
        // Per-procedure flag: true once we have emitted a LocalErrorScope guard in the current
        // SUB/FUNCTION body. Reset at the start of each GenSubDef / GenFunctionDef call.
        bool localErrGuardEmittedInProc = false;
        int32_t localErrGuardCounter = 0; // unique suffix for guard variable names
        std::string sourcePath;
        std::filesystem::path mainSourceDir;
        std::unordered_map<std::string, std::string> debugPathCache;
        // per-function error dispatch function name
        // FOR-loop generation index (reset per procedure for two-pass temp matching)
        int32_t forLoopGenIndex = 0;
        // True if the translation unit defines SUB _GL.
        bool hasGlSub = false;
        // True if this module emitted embedded $EXEICON bytes.
        bool hasEmittedExeIcon = false;
        // Tracks nesting of generated loops for _CONTINUE validation.
        int32_t loopDepth = 0;

        // ── Output helpers ────────────────────────────────────────────────────────
        std::ostream *out = nullptr;

        void Emit(std::string_view text);
        void EmitByteArray(std::string_view symbolName, const std::vector<unsigned char> &bytes);
        void EmitLine(std::string_view text = "");
        [[nodiscard]] std::string FormatDebugPath(std::string_view filePath);
        void EmitLineDirective(const SourceLocation &loc);

        // ── Header / preamble ─────────────────────────────────────────────────────
        void EmitPreamble(const TranslationUnit &tu);
        void IndexProcedures(const TranslationUnit &tu);
        void EmitCommonSerializationHelpers(const TranslationUnit &tu);
        void EmitMainWrapper();
        void EmitEpilogue();
        void EmitClearVariables();
        void EmitResumeDispatch(int64_t maxStmtId, bool isMainModule = false);

        int64_t EnsureErrorHandlerId(std::string_view label);
        void CollectErrorHandlerIds(const TranslationUnit &tu);
        void CollectErrorHandlerIdsFromStmt(const Stmt &stmt);
        void BuildErrorHandlerBlocks(const TranslationUnit &tu);
        void CollectTimerLabels(const TranslationUnit &tu);
        void CollectEventLabels(const TranslationUnit &tu, OnEventStmt::EventType eventType, std::vector<std::string> &outLabels);
        void EmitErrorHandlerThunks(const TranslationUnit &tu);
        void EmitTimerHandlerThunks(const TranslationUnit &tu);
        void EmitEventHandlerThunks(const TranslationUnit &tu, const std::vector<std::string> &labels, std::string_view prefix, bool &inThunkFlag);
        bool ProcBodyHasLocalError(const Stmt *body) const;
        [[nodiscard]] SourceLocation EffectiveLocation(const SourceLocation &loc) const;

        // ── Statement code gen ────────────────────────────────────────────────────
        void GenLock(const LockStmt &stmt);
        void GenKey(const KeyStmt &stmt);
        void GenOnEvent(const OnEventStmt &stmt);
        void GenStmt(const Stmt &stmt);
        void GenBlock(const BlockStmt &block);
        void GenAssign(const AssignStmt &assign);
        void GenDim(const DimStmt &dim);
        void GenConst(const ConstStmt &cst);
        void GenIf(const IfStmt &ifStmt);
        void GenSelect(const SelectStmt &sel);
        void GenDoLoop(const DoLoopStmt &doLoop);
        void GenWhile(const WhileStmt &whl);
        void GenSubDef(const SubDefStmt &sub);
        void GenFunctionDef(const FunctionDefStmt &fn);
        void GenDeclare(const DeclareStmt &decl);
        void GenPrint(const PrintStmt &print);
        void GenDraw(const DrawStmt &draw);
        void GenOut(const OutStmt &out);
        void GenRun(const RunStmt &run);
        void GenChain(const ChainStmt &chain);
        void GenInput(const InputStmt &input);
        void GenOpen(const OpenStmt &open);
        void GenClose(const CloseStmt &close);
        void GenCallStmt(const CallStmt &call);
        void GenGetPut(const GetPutStmt &gp);
        void GenData(const DataStmt &data);
        void GenField(const FieldStmt &stmt);
        void GenLSet(const LSetStmt &stmt);
        void GenMid(const MidStmt &stmt);
        void GenAsc(const AscStmt &stmt);
        void GenRead(const ReadStmt &read);
        void GenRestore(const RestoreStmt &restore);
        void GenLabel(const LabelStmt &label);
        void GenGoto(const GotoStmt &gt);
        void GenOnGoto(const OnGotoStmt &ogt);
        void GenTimer(const TimerStmt &timer);
        void GenSignal(const SignalStmt &stmt);
        void GenRaiseSignal(const RaiseSignalStmt &stmt);
        void GenUEvent(const UEventStmt &stmt);
        void GenSetUEvent(const SetUEventStmt &stmt);
        void GenGosub(const GosubStmt &gs);
        void GenReturn(const ReturnStmt &ret);
        void GenExit(const ExitStmt &ex);
        void GenContinue(const ContinueStmt &cont);
        void GenEnd(const EndStmt &end);
        void GenSystem(const SystemStmt &sys);
        void GenSwap(const SwapStmt &sw);
        void GenErase(const EraseStmt &er);
        void GenLine(const LineStmt &line);
        void GenCircle(const CircleStmt &circle);
        void GenPaint(const PaintStmt &paint);
        void GenPalette(const PaletteStmt &palette);
        void GenPset(const PsetStmt &pset);
        void GenWindow(const WindowStmt &window);
        void GenView(const ViewStmt &view);
        void GenViewPrint(const ViewPrintStmt &viewPrint);
        void GenMapTriangle(const MapTriangleStmt &mt);
        void GenDepthBuffer(const DepthBufferStmt &db);
        void GenPutImage(const PutImageStmt &pi);
        void GenOnError(const OnErrorStmt &oe);
        void GenResume(const ResumeStmt &res);
        void GenError(const ErrorStmt &err);
        void GenAssert(const AssertStmt &assertStmt);

        // ── Expression code gen ───────────────────────────────────────────────────
        // Returns the generated C++ expression as a string.
        std::string GenExpr(const Expr &expr);
        // Emit a function call with per-argument static_casts (used for _gl* wrappers).
        [[nodiscard]] std::string GenCastedCall(const CallStmt &call, std::string_view func, const std::vector<std::string> &argTypes);
        [[nodiscard]] std::string GenCastedCallExpr(const std::vector<ExprPtr> &args, std::string_view func, const std::vector<std::string> &argTypes);
        std::string GenIntLiteral(const IntLiteralExpr &lit);
        std::string GenFloatLiteral(const FloatLiteralExpr &lit);
        std::string GenStringLiteral(const StringLiteralExpr &lit);
        std::string GenVariable(const VariableExpr &var);
        std::string GenUnary(const UnaryExpr &unary);
        std::string GenBinary(const BinaryExpr &bin);
        std::string GenCall(const CallExpr &call);
        std::string GenIndex(const IndexExpr &idx);
        std::string GenArrayIndex(const std::string &name, const std::vector<ExprPtr> &indices, const TypeRef *knownType = nullptr);
        std::string GenArrayIndexExpr(const std::string &arrExpr, const TypeRef &arrayType, const std::vector<ExprPtr> &indices);
        std::string GenMember(const MemberExpr &mem);
        std::string GenCast(const CastExpr &cast);
        std::string GenCoordinate(const Coordinate &coord, bool isX);
        // Constructs a QBX::ArrayView<T> (or QBX::ArrayView<const T>) for an array argument.
        std::string GenArrayViewExpr(const Expr &expr, bool isConst, const TypeRef &paramType);
        // Returns a pointer to the first data element of any array expression.
        std::string GenArrayDataPtrExpr(const Expr &expr);
        // Returns a void* (or const void*) expression for an external array argument.
        std::string GenExternalArrayArg(const Expr &expr, bool isConst);
        // Returns pointer and remaining byte-size expressions for a GET/PUT graphics array argument.
        void GenGetPutArrayArg(const Expr &expr, bool isGet, std::string &ptrExpr, std::string &sizeExpr);

        // Tracks enclosing SELECT blocks for EXIT SELECT / EXIT CASE targets.
        struct SelectLabelContext {
            std::string endLabel;
            std::string nextCaseLabel;
        };

        std::vector<SelectLabelContext> selectLabelStack;

        [[nodiscard]] bool IsCheckingAt(const SourceLocation &loc) const {
            return opts.metadata ? opts.metadata->CheckingAt(EffectiveLocation(loc)) : true;
        }

        [[nodiscard]] static int32_t MemTypeFlags(const TypeRef *type);
        [[nodiscard]] std::string GenMemBlockExpr(const CallExpr &call, bool elementOnly);
        [[nodiscard]] std::string GenMemBlockForExpr(const Expr *arg, bool elementOnly);

        [[nodiscard]] bool IsAssignableExpr(const Expr &expr) const;
        [[nodiscard]] Symbol *FindVariableOrConstSymbol(std::string_view name) const;
        bool IsArrayReference(const Expr &expr) const;

        // Returns true if the expression denotes a const variable/parameter or a member/index
        // of a const object. Used to avoid binding const actuals to non-const BYREF formals.
        [[nodiscard]] bool IsConstExpression(const Expr &expr) const;

        // Returns true if a BYREF parameter must be bound to a temporary copy of `arg`.
        // Used to decide whether to wrap a call in an IIFE for temporary lifetime.
        [[nodiscard]] bool RequiresByRefTemp(const ParamDecl &param, const Expr *arg) const;

        // Returns the C++ argument expression for `arg` (or a parameter default).
        // If a temporary is required, `tempDecl` is set to its declaration and the
        // temporary's name is returned; otherwise `tempDecl` is left empty.
        std::string BuildCallArg(const ParamDecl &param, const Expr *arg, std::string &tempDecl, bool isExternal = false);

        // Generates a C++ expression for a call to a user-defined SUB or FUNCTION,
        // including BYREF temporary handling. Used for both statement and expression contexts.
        std::string BuildUserCallExpr(const std::string &name, const std::vector<ExprPtr> &args, Symbol *procSymbol, const SourceLocation &loc);

        bool TryResolveLenTypeToken(std::string_view token, TypeRef &out) const;
        [[nodiscard]] std::string LenTypeSizeExpr(const TypeRef &type) const;
        [[nodiscard]] std::string BasicTypeSizeExpr(const TypeRef &type) const;
        [[nodiscard]] static std::string DefaultValueExpr(const TypeRef &type);
        // For a dynamic-array TypeRef with dimensions, returns a C++ expression
        // that constructs a QBX::DArray with the declared lower bounds and sizes.
        [[nodiscard]] std::string DArrayInitExpr(const TypeRef &type) const;

        // For a fixed-size array, returns a C++ expression pointing to the first
        // data element.
        [[nodiscard]] std::string FixedArrayDataPtrExpr(const TypeRef &type, const std::string &arrExpr) const;
        [[nodiscard]] std::string GenFixedArrayIndex(std::string_view arrExpr, const TypeRef &type, const std::vector<ExprPtr> &indices);
        [[nodiscard]] std::string GenTypedInitializerList(const InitializerListExpr &initList, const TypeRef *targetType, std::size_t dimIndex = 0);

        // Returns the innermost element type of an array (e.g. INTEGER for a 2D INTEGER array).
        [[nodiscard]] const TypeRef *LeafElementType(const TypeRef &type) const;

        // True if a fixed array's data elements form a single contiguous block.
        [[nodiscard]] bool IsFixedArrayDataContiguous(const TypeRef &type) const;

        // ── Identifier mangling ────────────────────────────────────────────────────
        // Converts a BASIC identifier to a safe C++ identifier following the
        // VAR_<CPPTYPE>_name scheme.
        [[nodiscard]] std::string VarTypePrefix(const TypeRef &type) const;
        [[nodiscard]] std::string MangleVar(std::string_view name, const TypeRef &type, const std::string &commonBlock = "") const;
        [[nodiscard]] std::string MangleSub(std::string_view name) const;
        [[nodiscard]] std::string MangleFunction(std::string_view name, const TypeRef &returnType) const;
        [[nodiscard]] std::string MangleType(std::string_view name) const;
        [[nodiscard]] std::string MangleLabel(std::string_view name) const;
        // Mangles a TYPE field name so it cannot collide with C++ reserved words or
        // names introduced by runtime/system headers (e.g. 'class', 'type', 'min').
        [[nodiscard]] static std::string MangleField(std::string_view name);
        // Mangles an ENUM member name for the same reason.
        [[nodiscard]] static std::string MangleEnumMember(std::string_view name);
        [[nodiscard]] std::string ResolveConstInlineValue(std::string_view name) const;
        [[nodiscard]] std::string EmitParamType(const TypeRef &type, bool isArray, bool byVal, bool isConst = false) const;
        [[nodiscard]] std::string ByRefTempType(const TypeRef &type, bool isArray, bool isConst = false) const;
        [[nodiscard]] static std::string EscapeCppStringLiteral(std::string_view text);
        static std::string CanonicalConstName(std::string_view name);

        // ── FOR-loop temp collection (two-pass for indirect-goto compatibility) ──
        struct ForLoopTempInfo {
            std::string stepVar;
            std::string limitVar;
            int64_t loopVarStmtId = 0; // Statement ID of the FOR statement
        };

        std::vector<ForLoopTempInfo> functionForLoopTemporaries;
        int32_t currentProcForTempCount = 0;
        void CollectForLoopTemperies(const Stmt &stmt);
        void EmitForLoopTempPrologue();

        // ── Select-case temp collection (two-pass for indirect-goto compatibility) ──
        struct SelectCaseTempInfo {
            std::string testVar;
            std::string matchedVar;
            std::string testType;
        };

        std::vector<SelectCaseTempInfo> functionSelectCaseTemporaries;
        int32_t currentProcSelectGenIndex = 0;
        void CollectSelectCaseTemps(const Stmt &stmt);
        void EmitSelectCaseTempPrologue();

        // ── Local variable collection (two-pass for indirect-goto compatibility) ──
        struct LocalVarInfo {
            std::string name;                 // mangled C++ variable name
            std::string baseName;             // canonical (uppercase) BASIC identifier
            std::string type;                 // C++ type name
            std::shared_ptr<TypeRef> typeRef; // resolved type for expression lookup
            bool isFixedArray = false;
            bool isParam = false;
            bool isStatic = false;
            std::vector<std::pair<std::string, std::string>> companionVars; // (varName, initExpr)
        };

        std::vector<LocalVarInfo> functionLocalVariables;
        std::unordered_set<std::string> currentProcLabels;
        std::unordered_set<std::string> currentProcParamNames;
        bool currentProcIsStatic = false;
        void CollectLocalVariables(const Stmt &stmt);
        void CollectLabels(const Stmt &stmt);
        void CollectStmtExpressions(const Stmt &stmt);
        void CollectExprVariables(const Expr &expr);
        void CollectLocalVariable(std::string_view name, std::shared_ptr<TypeRef> typeRef = nullptr, bool isArray = false, std::size_t arrayDims = 0);
        bool IsParameterName(std::string_view name) const;
        bool IsGlobalOrKnownName(std::string_view name) const;
        std::shared_ptr<TypeRef> FindLocalArrayType(std::string_view name) const;
        void EmitLocalVariablePrologue();
        // DATA/READ flat buffer. Collected across the whole translation unit,
        // emitted as a static byte buffer + offset table, and initialised once.
        std::vector<std::string> dataItems;
        std::unordered_map<std::string, size_t> dataLabelOffsets;
        void CollectFileScopeData(const TranslationUnit &tu);
        void CollectModuleConstants(const TranslationUnit &tu);
        void EmitDataArrays();
        void EmitFileScopeData();
    };

} // namespace QBC

namespace QBC {

    inline CodeGenerator::CodeGenerator(DiagnosticSink &sink, SymbolTable &symbols, TypeSystem &types, CodeGenOptions opts)
        : sink(sink), symbols(symbols), types(types), opts(std::move(opts)) {}

    inline bool CodeGenerator::Generate(const TranslationUnit &tu, std::ostream &outStream) {
        out = &outStream;
        sourcePath = tu.fileName;
        debugPathCache.clear();
        if (!sourcePath.empty() && sourcePath != "<stdin>" && sourcePath != "<unknown>") {
            mainSourceDir = ResolveCanonicalPath(std::filesystem::path(sourcePath)).parent_path();
        } else {
            std::error_code ec;
            mainSourceDir = std::filesystem::current_path(ec);
        }
        constInlineScopes.clear();
        constInlineScopes.emplace_back();
        stmtIdCounter = 0;
        errorHandlerIds.clear();
        nextErrorHandlerId = 1;
        CollectErrorHandlerIds(tu);
        BuildErrorHandlerBlocks(tu);
        CollectTimerLabels(tu);
        CollectEventLabels(tu, OnEventStmt::EventType::Signal, signalLabels);
        CollectEventLabels(tu, OnEventStmt::EventType::UEvent, ueventLabels);
        CollectEventLabels(tu, OnEventStmt::EventType::Strig, strigLabels);
        IndexProcedures(tu);
        CollectFileScopeData(tu);
        CollectModuleConstants(tu);
        EmitPreamble(tu);
        EmitDataArrays();
        EmitLine("static int64_t QBC_GlobalErrorDispatch(int64_t labelId);");
        for (const auto &label : timerLabels) {
            EmitLine("static int64_t __qbc_timer_handler_" + MangleLabel(label) + "();");
        }
        for (const auto &label : signalLabels) {
            EmitLine("static int64_t __qbc_signal_handler_" + MangleLabel(label) + "();");
        }
        for (const auto &label : ueventLabels) {
            EmitLine("static int64_t __qbc_uevent_handler_" + MangleLabel(label) + "();");
        }
        for (const auto &label : strigLabels) {
            EmitLine("static int64_t __qbc_strig_handler_" + MangleLabel(label) + "();");
        }
        EmitErrorHandlerThunks(tu);
        EmitTimerHandlerThunks(tu);
        EmitEventHandlerThunks(tu, signalLabels, "__qbc_signal_handler_", inSignalHandlerThunk);
        EmitEventHandlerThunks(tu, ueventLabels, "__qbc_uevent_handler_", inUEventHandlerThunk);
        EmitEventHandlerThunks(tu, strigLabels, "__qbc_strig_handler_", inStrigHandlerThunk);

        // First pass: emit all SUB and FUNCTION definitions before main()
        for (const StmtPtr &stmt : tu.statements) {
            if (stmt) {
                if (dynamic_cast<const SubDefStmt *>(stmt.get()) || dynamic_cast<const FunctionDefStmt *>(stmt.get())) {
                    GenStmt(*stmt);
                }
            }
        }

        if (opts.isMainModule) {
            EmitMainWrapper();

            // Initialize the DATA/READ backing store before main body.
            EmitFileScopeData();

            // Two-pass for main() body: collect all FOR-loop temporaries and local variables first, emit at function scope
            // before any labels, then generate normal code.
            functionForLoopTemporaries.clear();
            currentProcForTempCount = 0;
            forLoopGenIndex = 0;
            functionLocalVariables.clear();
            functionSelectCaseTemporaries.clear();
            currentProcSelectGenIndex = 0;
            currentProcLabels.clear();
            for (const StmtPtr &stmt : tu.statements) {
                if (stmt && !dynamic_cast<const SubDefStmt *>(stmt.get()) && !dynamic_cast<const FunctionDefStmt *>(stmt.get())) {
                    CollectLabels(*stmt);
                }
            }
            currentProcSelectGenIndex = 0;
            for (const auto &stmt : tu.statements) {
                if (stmt && !dynamic_cast<const SubDefStmt *>(stmt.get()) && !dynamic_cast<const FunctionDefStmt *>(stmt.get())) {
                    CollectForLoopTemperies(*stmt);
                    CollectLocalVariables(*stmt);
                    CollectSelectCaseTemps(*stmt);
                }
            }
            EmitForLoopTempPrologue();
            EmitLocalVariablePrologue();
            EmitSelectCaseTempPrologue();
            EmitLine("while (true) {");
            EmitLine("try {");
            EmitLine("if (__qbc_resume_stmt != 0) goto __qbc_resume_dispatch;");

            // Second pass: emit all other statements within main()
            for (const StmtPtr &stmt : tu.statements) {
                if (stmt) {
                    if (!dynamic_cast<const SubDefStmt *>(stmt.get()) && !dynamic_cast<const FunctionDefStmt *>(stmt.get())) {
                        GenStmt(*stmt);
                    }
                }
            }

            EmitEpilogue();
        }

        return !sink.HasErrors();
    }

    inline void CodeGenerator::Emit(std::string_view text) {
        (*out) << text;
    }

    inline void CodeGenerator::EmitByteArray(std::string_view symbolName, const std::vector<unsigned char> &bytes) {
        EmitLine("static const unsigned char " + std::string(symbolName) + "[] = {");
        if (!bytes.empty()) {
            for (std::size_t i = 0; i < bytes.size(); ++i) {
                if (i > 0) {
                    if (i % 12 == 0) {
                        Emit(",\n");
                    } else {
                        Emit(", ");
                    }
                }
                std::ostringstream cell;
                cell << "0x" << std::hex << std::uppercase << static_cast<int32_t>(bytes[i]);
                Emit(cell.str());
            }
            Emit("\n");
        }
        EmitLine("};");
        EmitLine("static constexpr std::size_t " + std::string(symbolName) + "_SIZE = " + std::to_string(bytes.size()) + ";");
    }

    inline void CodeGenerator::EmitLine(std::string_view text) {
        if (text.empty()) {
            return;
        }
        Emit(text);
        Emit("\n");
    }

    inline std::string CodeGenerator::FormatDebugPath(std::string_view filePath) {
        const std::string rawKey(filePath);
        auto it = debugPathCache.find(rawKey);
        if (it != debugPathCache.end()) {
            return it->second;
        }

        auto cacheAndReturn = [&](std::string result) -> std::string {
            debugPathCache.emplace(rawKey, result);
            return result;
        };

        if (rawKey.empty() || rawKey == "<stdin>" || rawKey == "<unknown>") {
            return cacheAndReturn(rawKey);
        }

        const std::filesystem::path absTarget = ResolveCanonicalPath(std::filesystem::path(rawKey));

        if (opts.absoluteDebugPaths || mainSourceDir.empty()) {
            return cacheAndReturn(absTarget.generic_string());
        }

        std::error_code ec;
        std::filesystem::path relTarget = std::filesystem::relative(absTarget, mainSourceDir, ec);
        if (!ec && !relTarget.empty()) {
            return cacheAndReturn(relTarget.generic_string());
        }

        return cacheAndReturn(absTarget.generic_string());
    }

    inline void CodeGenerator::EmitLineDirective(const SourceLocation &loc) {
        if (!opts.emitLineDirectives || !loc.IsValid()) {
            return;
        }
        const std::string &rawFile = loc.file.empty() ? sourcePath : loc.file;
        const std::string formattedPath = FormatDebugPath(rawFile);
        EmitLine("#line " + std::to_string(loc.line) + " \"" + EscapeCppStringLiteral(formattedPath) + "\"");
    }

    inline void CodeGenerator::IndexProcedures(const TranslationUnit &tu) {
        subDefs.clear();
        functionDefs.clear();
        std::function<void(const Stmt *)> collect = [&](const Stmt *stmt) {
            if (!stmt) {
                return;
            }
            if (auto *sub = dynamic_cast<const SubDefStmt *>(stmt)) {
                subDefs[MangleSub(sub->name)] = sub;
                collect(sub->body.get());
            } else if (auto *fn = dynamic_cast<const FunctionDefStmt *>(stmt)) {
                functionDefs[MangleFunction(fn->name, fn->returnType)] = fn;
                collect(fn->body.get());
            } else if (auto *block = dynamic_cast<const BlockStmt *>(stmt)) {
                for (const StmtPtr &s : block->body) {
                    collect(s.get());
                }
            } else if (auto *ifStmt = dynamic_cast<const IfStmt *>(stmt)) {
                for (const auto &branch : ifStmt->branches) {
                    collect(branch.body.get());
                }
            } else if (auto *select = dynamic_cast<const SelectStmt *>(stmt)) {
                for (const auto &c : select->cases) {
                    collect(c.body.get());
                }
            } else if (auto *forStmt = dynamic_cast<const ForStmt *>(stmt)) {
                collect(forStmt->body.get());
            } else if (auto *whileStmt = dynamic_cast<const WhileStmt *>(stmt)) {
                collect(whileStmt->body.get());
            } else if (auto *doStmt = dynamic_cast<const DoLoopStmt *>(stmt)) {
                collect(doStmt->body.get());
            }
        };
        for (const StmtPtr &stmt : tu.statements) {
            collect(stmt.get());
        }
    }

    inline void CodeGenerator::EmitPreamble(const TranslationUnit &tu) {
        EmitLine("#include \"qbx.hpp\"");
        EmitLine("#include \"qbx_memory.hpp\"");
        EmitLine("#include \"qbx_codegen_macros.hpp\"");
        EmitLine("#include <array>");
        EmitLine("#include <cstddef>");
        EmitLine("#include <memory>");
        EmitLine("#include <sstream>");
        EmitLine("#include <type_traits>");
        EmitLine("#include <utility>");
        EmitLine("#include <vector>");
        EmitLine("#if defined(_WIN32)");
        EmitLine("#ifndef NOMINMAX");
        EmitLine("#define NOMINMAX");
        EmitLine("#endif");
        EmitLine("#ifndef NOGDI");
        EmitLine("#define NOGDI");
        EmitLine("#endif");
        EmitLine("#ifndef WIN32_LEAN_AND_MEAN");
        EmitLine("#define WIN32_LEAN_AND_MEAN");
        EmitLine("#endif");
        EmitLine("#include <windows.h>");
        EmitLine("#undef RGB");
        EmitLine("#undef LoadImage");
        EmitLine("#undef PlaySound");
        EmitLine("#undef MessageBox");
        EmitLine("#undef SendMessage");
        EmitLine("#undef GetMessage");
        EmitLine("#undef Rectangle");
        EmitLine("#undef Polygon");
        EmitLine("#undef Yield");
        EmitLine("#undef CreateDirectory");
        EmitLine("#undef RemoveDirectory");
        EmitLine("#else");
        EmitLine("#include <dlfcn.h>");
        EmitLine("#endif");

        // Emit UDT declarations before globals/prototypes so TYPE_ names resolve.
        // TYPE definitions may be wrapped in BlockStmt by leading line numbers,
        // so recurse into blocks while preserving source order.
        std::function<void(const Stmt *)> emitTypes = [&](const Stmt *stmt) {
            if (!stmt) {
                return;
            }
            if (auto *enumDef = dynamic_cast<const EnumDefStmt *>(stmt)) {
                std::string enumKey = QBX::String::ToUpper(enumDef->name);
                const EnumInfo *registeredEnum = types.FindEnum(enumKey);
                std::string cppType = registeredEnum && registeredEnum->underlyingType ? registeredEnum->underlyingType->CppTypeName() : "int32_t";
                EmitLine("using TYPE_" + QBX::String::ToUpperIdentifier(enumDef->name) + " = " + cppType + ";");
                EmitLine("namespace ENUM_" + QBX::String::ToUpperIdentifier(enumDef->name) + " {");
                {
                    if (registeredEnum) {
                        for (const auto &m : registeredEnum->members) {
                            std::string valStr;
                            if (m.isUnsigned) {
                                valStr = std::to_string(m.uintValue) + "ULL";
                            } else {
                                valStr = std::to_string(m.value) + "LL";
                            }
                            EmitLine("constexpr " + cppType + " " + MangleEnumMember(m.name) + " = static_cast<" + cppType + ">(" + valStr + ");");
                        }
                    } else {
                        for (const auto &m : enumDef->members) {
                            std::string valStr;
                            if (m.isUnsigned) {
                                valStr = std::to_string(m.evaluatedUint) + "ULL";
                            } else {
                                valStr = std::to_string(m.evaluatedValue) + "LL";
                            }
                            EmitLine("constexpr " + cppType + " " + MangleEnumMember(m.name) + " = static_cast<" + cppType + ">(" + valStr + ");");
                        }
                    }
                }
                EmitLine("}");
                return;
            }
            if (auto *typeDef = dynamic_cast<const TypeDefStmt *>(stmt)) {
                std::string typeKey = typeDef->resolvedTypeName.empty() ? QBX::String::ToUpper(typeDef->name) : typeDef->resolvedTypeName;
                const UserTypeInfo *registeredType = types.FindUserType(typeKey);
                const TypePacking resolvedPacking = registeredType ? registeredType->packing : typeDef->packing;
                const bool isPacked = (resolvedPacking != TypePacking::Aligned);
                if (isPacked) {
                    EmitLine("#pragma pack(push, 1)");
                }
                EmitLine("struct " + MangleType(typeKey) + " {");
                {
                    for (const TypeField &field : typeDef->fields) {
                        const TypeRef *fieldType = nullptr;
                        if (registeredType) {
                            if (const UserTypeField *registeredField = registeredType->FindField(field.name)) {
                                fieldType = registeredField->type.get();
                            }
                        }
                        const TypeRef &resolvedType = fieldType ? *fieldType : field.type;
                        if (resolvedType.IsArray() && resolvedType.dynamicArray && !resolvedType.dimensions.empty()) {
                            EmitLine(resolvedType.CppTypeName() + " " + MangleField(field.name) + " = " + DArrayInitExpr(resolvedType) + ";");
                        } else {
                            EmitLine(resolvedType.CppTypeName() + " " + MangleField(field.name) + "{};");
                        }
                    }
                }
                EmitLine("};");
                if (isPacked) {
                    EmitLine("#pragma pack(pop)");
                }
                const std::string mangledStruct = MangleType(typeKey);
                EmitLine("inline void QbcCommonWrite(std::vector<uint8_t> &__out, const " + mangledStruct + " &__v) {");
                if (typeDef->fields.empty()) {
                    EmitLine("(void)__out;");
                    EmitLine("(void)__v;");
                } else {
                    for (const TypeField &field : typeDef->fields) {
                        EmitLine("QBX::System::CommonIO::WriteAny(__out, __v." + MangleField(field.name) + ");");
                    }
                }
                EmitLine("}");
                EmitLine("inline bool QbcCommonRead(const uint8_t *__in, std::size_t __sz, std::size_t &__pos, " + mangledStruct + " &__v) {");
                if (typeDef->fields.empty()) {
                    EmitLine("(void)__in;");
                    EmitLine("(void)__sz;");
                    EmitLine("(void)__pos;");
                    EmitLine("(void)__v;");
                    EmitLine("return true;");
                } else {
                    std::string expr;
                    for (size_t i = 0; i < typeDef->fields.size(); ++i) {
                        if (i > 0) {
                            expr += " && ";
                        }
                        expr += "QBX::System::CommonIO::ReadAny(__in, __sz, __pos, __v." + MangleField(typeDef->fields[i].name) + ")";
                    }
                    EmitLine("return " + expr + ";");
                }
                EmitLine("}");
                return;
            }
            if (auto *block = dynamic_cast<const BlockStmt *>(stmt)) {
                for (const StmtPtr &s : block->body) {
                    emitTypes(s.get());
                }
                return;
            }
            // A TYPE cannot be nested inside control structures, but scanning
            // the remaining containers keeps the traversal complete.
            if (auto *sub = dynamic_cast<const SubDefStmt *>(stmt)) {
                emitTypes(sub->body.get());
                return;
            }
            if (auto *fn = dynamic_cast<const FunctionDefStmt *>(stmt)) {
                emitTypes(fn->body.get());
                return;
            }
            if (auto *ifStmt = dynamic_cast<const IfStmt *>(stmt)) {
                for (const auto &branch : ifStmt->branches) {
                    emitTypes(branch.body.get());
                }
                return;
            }
            if (auto *select = dynamic_cast<const SelectStmt *>(stmt)) {
                for (const auto &c : select->cases) {
                    emitTypes(c.body.get());
                }
                return;
            }
            if (auto *forStmt = dynamic_cast<const ForStmt *>(stmt)) {
                emitTypes(forStmt->body.get());
                return;
            }
            if (auto *whileStmt = dynamic_cast<const WhileStmt *>(stmt)) {
                emitTypes(whileStmt->body.get());
                return;
            }
            if (auto *doStmt = dynamic_cast<const DoLoopStmt *>(stmt)) {
                emitTypes(doStmt->body.get());
                return;
            }
        };

        for (const StmtPtr &stmt : tu.statements) {
            emitTypes(stmt.get());
        }

        hasEmittedExeIcon = false;
        if (opts.metadata) {
            auto sanitizeName = [](std::string_view name) { return QBX::String::ToUpperIdentifier(name); };

            for (const EmbeddedAsset &asset : opts.metadata->embeddedAssets) {
                std::ifstream input(asset.resolvedPath, std::ios::binary);
                std::vector<unsigned char> bytes;
                if (input) {
                    bytes.assign(std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>());
                }

                const std::string symbolName = "EMBED_ASSET_" + sanitizeName(asset.handle);
                EmitByteArray(symbolName, bytes);
            }

            EmitLine("static QBX::DString FUNC__EMBEDDED(const QBX::DString &handle) {");
            for (const EmbeddedAsset &asset : opts.metadata->embeddedAssets) {
                const std::string symbolName = "EMBED_ASSET_" + sanitizeName(asset.handle);
                EmitLine("if (handle == QBX::DString(\"" + asset.handle + "\")) return QBX::DString(reinterpret_cast<const char *>(" + symbolName +
                         "), static_cast<intptr_t>(" + symbolName + "_SIZE));");
            }
            EmitLine("return QBX::DString();");
            EmitLine("}");

            if (opts.isMainModule && opts.metadata->hasExeIcon && !opts.metadata->exeIconPath.empty()) {
                std::ifstream iconInput(opts.metadata->exeIconPath, std::ios::binary);
                std::vector<unsigned char> iconBytes;
                if (iconInput) {
                    iconBytes.assign(std::istreambuf_iterator<char>(iconInput), std::istreambuf_iterator<char>());
                }
                if (!iconBytes.empty()) {
                    EmitByteArray("__qbc_exeicon_bytes", iconBytes);
                    hasEmittedExeIcon = true;
                }
            }

            if (opts.isMainModule && !opts.metadata->versionInfo.empty()) {
                std::string metaBlock = "QBX64_VERSIONINFO\n";
                for (const VersionInfoEntry &entry : opts.metadata->versionInfo) {
                    metaBlock += entry.key + "=" + entry.value + "\n";
                }
                EmitLine("#if defined(__ELF__)");
                EmitLine("__attribute__((used, section(\".qbx64_versioninfo\")))");
                EmitLine("static const char __qbc_versioninfo_elf[] = \"" + EscapeCppStringLiteral(metaBlock) + "\";");
                EmitLine("#endif");
            }
        }

        for (const Symbol *symbol : symbols.RootScope()->AllSymbols()) {
            if (!symbol || (symbol->kind != SymbolKind::Variable && symbol->kind != SymbolKind::Array)) {
                continue;
            }
            std::string typeName = symbol->type ? symbol->type->CppTypeName() : std::string("int32_t");
            std::string varName = MangleVar(symbol->name, symbol->type ? *symbol->type : *BuiltinType::Long());

            std::string linkage = "static ";
            if (!symbol->commonBlock.empty()) {
                linkage = "inline ";
                EmitLine("namespace COMMON_" + QBX::String::ToUpperIdentifier(symbol->commonBlock) + " {");
            }

            if (symbol->type && symbol->type->IsArray()) {
                const bool isFixed = symbol->type->IsFixedArray();
                const std::size_t ndims = symbol->type->dimensions.size();
                EmitLine("// [" + symbol->name + ": IsFixed=" + (isFixed ? std::string("YES") : "NO") + " ndims=" + std::to_string(ndims) + "]");
                if (isFixed) {
                    EmitLine(linkage + typeName + " " + varName + ";");
                } else if (symbol->isImplicit) {
                    // Implicit dynamic arrays (created by first use) have no REDIM statement,
                    // so initialise the descriptor here with their default bounds.
                    std::string lbList = "{";
                    std::string szList = "{";
                    for (std::size_t d = 0; d < ndims; ++d) {
                        const TypeRef::Dimension &dim = symbol->type->dimensions[d];
                        int64_t extent = (dim.upper - dim.lower) + 1;
                        if (extent < 0) {
                            extent = 0;
                        }
                        if (d > 0) {
                            lbList += ", ";
                            szList += ", ";
                        }
                        lbList += std::to_string(dim.lower) + "LL";
                        szList += std::to_string(extent) + "LL";
                    }
                    lbList += "}";
                    szList += "}";
                    EmitLine(linkage + typeName + " " + varName + "(" + lbList + ", " + szList + ");");
                } else {
                    // Explicit DIM SHARED / module-level arrays are initialised by GenDim.
                    EmitLine(linkage + typeName + " " + varName + ";");
                }
            } else {
                EmitLine(linkage + typeName + " " + varName + "{};");
            }

            if (!symbol->commonBlock.empty()) {
                EmitLine("}");
            }
        }

        if (opts.isMainModule) {
            EmitCommonSerializationHelpers(tu);
        }

        // Emit forward declarations for SUBs and FUNCTIONs to allow mutual recursion.
        // External DECLARE wrappers are defined below, so they do not need prototypes here.
        for (const Symbol *symbol : symbols.RootScope()->AllSymbols()) {
            if (!symbol || symbol->isExternal)
                continue;
            if (symbol->kind == SymbolKind::Sub) {
                std::ostringstream sig;
                auto subIt = subDefs.find(MangleSub(symbol->name));
                if (subIt != subDefs.end() && subIt->second) {
                    const SubDefStmt &sub = *subIt->second;
                    for (size_t i = 0; i < sub.params.size(); ++i) {
                        const ParamDecl &param = sub.params[i];
                        TypeRef paramType = param.type;
                        if (paramType.kind == TypeRef::Kind::Unknown) {
                            paramType.kind = TypeRef::Kind::Single;
                        }
                        if (i) {
                            sig << ", ";
                        }
                        sig << EmitParamType(paramType, param.isArray, param.byVal, param.isConst);
                        sig << MangleVar(param.name, paramType);
                    }
                } else if (!symbol->params.empty()) {
                    for (size_t i = 0; i < symbol->params.size(); ++i) {
                        const ParamSpec &param = symbol->params[i];
                        TypeRef paramType = param.type ? *param.type : TypeRef{};
                        if (paramType.kind == TypeRef::Kind::Unknown) {
                            paramType.kind = TypeRef::Kind::Single;
                        }
                        if (i) {
                            sig << ", ";
                        }
                        sig << EmitParamType(paramType, param.isArray, param.byVal, param.isConst);
                        sig << MangleVar(param.name, paramType);
                    }
                }
                EmitLine("void " + MangleSub(symbol->name) + "(" + sig.str() + ");");
            } else if (symbol->kind == SymbolKind::Function) {
                TypeRef retType = symbol->type ? *symbol->type : TypeRef{};
                if (retType.kind == TypeRef::Kind::Unknown) {
                    retType = TypeRefValueFromSuffix(symbol->name);
                }
                std::string returnType = retType.CppTypeName();
                std::ostringstream sig;
                auto fnIt = functionDefs.find(MangleFunction(symbol->name, retType));
                bool returnsByRef = symbol->returnByRef;
                if (fnIt != functionDefs.end() && fnIt->second) {
                    const FunctionDefStmt &fn = *fnIt->second;
                    returnsByRef = fn.returnByRef;
                    for (size_t i = 0; i < fn.params.size(); ++i) {
                        const ParamDecl &param = fn.params[i];
                        TypeRef paramType = param.type;
                        if (paramType.kind == TypeRef::Kind::Unknown) {
                            paramType.kind = TypeRef::Kind::Single;
                        }
                        if (i) {
                            sig << ", ";
                        }
                        sig << EmitParamType(paramType, param.isArray, param.byVal, param.isConst);
                        sig << MangleVar(param.name, paramType);
                    }
                } else if (!symbol->params.empty()) {
                    for (size_t i = 0; i < symbol->params.size(); ++i) {
                        const ParamSpec &param = symbol->params[i];
                        TypeRef paramType = param.type ? *param.type : TypeRef{};
                        if (paramType.kind == TypeRef::Kind::Unknown) {
                            paramType.kind = TypeRef::Kind::Single;
                        }
                        if (i) {
                            sig << ", ";
                        }
                        sig << EmitParamType(paramType, param.isArray, param.byVal, param.isConst);
                        sig << MangleVar(param.name, paramType);
                    }
                }
                EmitLine(returnType + (returnsByRef ? " &" : " ") + MangleFunction(symbol->name, retType) + "(" + sig.str() + ");");
            }
        }

        // External DECLARE handling:
        // emit wrappers that resolve symbols at runtime from the declared library.
        auto isAbsoluteLibPath = [](const std::string &libPath) -> bool {
            if (libPath.empty()) {
                return false;
            }
            if (std::filesystem::path(libPath).is_absolute()) {
                return true;
            }
            // Windows absolute paths can be detected even when the compiler is
            // running on a non-Windows host.
            if (libPath.size() >= 3 && ((libPath[0] >= 'A' && libPath[0] <= 'Z') || (libPath[0] >= 'a' && libPath[0] <= 'z')) && libPath[1] == ':' &&
                (libPath[2] == '\\' || libPath[2] == '/')) {
                return true;
            }
            return false;
        };

        std::unordered_map<std::string, std::string> externalHeaderForLib;
        {
            std::set<std::string> emittedHeaderIncludes;
            std::set<std::string> staticLibs;
            for (const Symbol *symbol : symbols.RootScope()->AllSymbols()) {
                if (!symbol || !symbol->isExternal || symbol->libName.empty()) {
                    continue;
                }
                std::filesystem::path sourceDir = std::filesystem::path(symbol->declaredAt.file).parent_path();
                std::filesystem::path headerPath = sourceDir / (symbol->libName + ".h");
                if (!std::filesystem::exists(headerPath)) {
                    headerPath = sourceDir / (symbol->libName + ".hpp");
                }
                if (std::filesystem::exists(headerPath)) {
                    std::string headerPathStr = std::filesystem::absolute(headerPath).string();
                    externalHeaderForLib[symbol->libName] = headerPathStr;
                    if (emittedHeaderIncludes.insert(headerPathStr).second) {
                        EmitLine("#include \"" + headerPathStr + "\"");
                    }
                }

                auto findStaticLib = [&]() -> std::string {
                    std::string libBase = symbol->libName;
                    if (QBX::String::BeginsWith(libBase, "./")) {
                        libBase = libBase.substr(2);
                    }
                    const bool absolute = isAbsoluteLibPath(symbol->libName);
                    for (const std::string &candidate : {libBase + ".a", libBase + ".o", "lib" + libBase + ".a", "lib" + libBase + ".o"}) {
                        // For absolute paths, the candidate is already a complete path; for
                        // relative paths it is resolved against the source directory.
                        std::filesystem::path libPath = absolute ? std::filesystem::path(candidate) : sourceDir / candidate;
                        if (std::filesystem::exists(libPath)) {
                            return std::filesystem::absolute(libPath).string();
                        }
                    }
                    return {};
                };

                auto hasDynamicLib = [&]() -> bool {
                    if (symbol->libName.empty()) {
                        return false;
                    }
                    std::string libBase = symbol->libName;
                    if (QBX::String::BeginsWith(libBase, "./")) {
                        libBase = libBase.substr(2);
                    }
                    const bool absolute = isAbsoluteLibPath(symbol->libName);
                    std::vector<std::string> candidates = {symbol->libName, symbol->libName + ".so", symbol->libName + ".dylib", symbol->libName + ".dll"};
                    if (!absolute) {
                        candidates.push_back("./lib" + libBase + ".so");
                        candidates.push_back("./lib" + libBase + ".dylib");
                    }
                    for (const std::string &candidate : candidates) {
                        std::filesystem::path libPath = absolute ? std::filesystem::path(candidate) : sourceDir / candidate;
                        if (std::filesystem::exists(libPath)) {
                            return true;
                        }
                    }
                    return false;
                };

                bool wantsStatic = symbol->isStaticLib || symbol->isCustomTypeLib;
                if (!wantsStatic && !symbol->isDynamicLib) {
                    // Default DECLARE LIBRARY: use a static archive only when no dynamic library is present.
                    wantsStatic = !hasDynamicLib() && !findStaticLib().empty();
                }
                if (wantsStatic) {
                    std::string libPath = findStaticLib();
                    if (!libPath.empty()) {
                        staticLibs.insert(libPath);
                    }
                }
            }
            extraLinkerFlags.assign(staticLibs.begin(), staticLibs.end());
        }

        for (const Symbol *symbol : symbols.RootScope()->AllSymbols()) {
            if (!symbol || !symbol->isExternal || !symbol->isReferenced) {
                continue;
            }

            auto stripTypeSuffix = [](std::string_view name) -> std::string { return std::string(StripTypeSuffix(name)); };

            std::string cSymbolName = symbol->aliasName;
            if (cSymbolName.empty() && !symbol->originalName.empty()) {
                cSymbolName = symbol->originalName;
            }
            if (cSymbolName.empty()) {
                cSymbolName = symbol->name;
            }
            cSymbolName = stripTypeSuffix(cSymbolName);
            // dlsym/GetProcAddress must use the alias/original casing supplied by the user.
            // For unaliased declarations we keep the original casing too; C libraries that
            // export mixed-case names (e.g. "Max<int>") rely on it.
            std::string cSymbolLookupName = cSymbolName;

            std::string libLiteral = symbol->libName;
            std::string libBase = libLiteral;
            if (QBX::String::BeginsWith(libBase, "./")) {
                libBase = libBase.substr(2);
            }

            // DECLARE LIBRARY/ALIAS/CDECL bindings are pure C/C++ interop: STRINGs and
            // fixed strings are passed as char*, BYREF numerics as pointers, arrays as
            // pointer-to-data. QBX64 internal types (QBX::DString, QBX::FString) are not
            // exposed across the boundary.

            TypeRef retType = symbol->type ? *symbol->type : TypeRef{};
            if (retType.kind == TypeRef::Kind::Unknown && symbol->kind == SymbolKind::Function) {
                retType = TypeRefValueFromSuffix(symbol->name);
            }
            std::string returnType = (symbol->kind == SymbolKind::Sub) ? "void" : retType.CppTypeName();
            std::string cReturnType = returnType;
            if (retType.IsString()) {
                cReturnType = "const char*";
            } else if (retType.kind == TypeRef::Kind::Offset || retType.kind == TypeRef::Kind::UnsignedOffset) {
                cReturnType = "void*";
            }

            auto emitParamLists = [&](std::ostringstream &sig, std::ostringstream &cArgs, std::ostringstream &types) {
                for (size_t i = 0; i < symbol->params.size(); ++i) {
                    const ParamSpec &param = symbol->params[i];
                    TypeRef paramType = param.type ? *param.type : TypeRef{};
                    if (paramType.kind == TypeRef::Kind::Unknown) {
                        paramType.kind = TypeRef::Kind::Single;
                    }
                    if (i) {
                        sig << ", ";
                        cArgs << ", ";
                        types << ", ";
                    }
                    std::string paramName = MangleVar(param.name, paramType);

                    if (param.isArray) {
                        const TypeRef *elemType = paramType.IsArray() ? LeafElementType(paramType) : &paramType;
                        std::string elemTypeName = (elemType && elemType->kind != TypeRef::Kind::Any) ? elemType->CppTypeName() : "void";
                        std::string ptrType = (param.isConst ? std::string("const ") : std::string{}) + elemTypeName + "*";
                        sig << (param.isConst ? "const void* " : "void* ") << paramName;
                        cArgs << (elemTypeName == "void" ? paramName : ("static_cast<" + ptrType + ">(" + paramName + ")"));
                        types << (param.isConst ? "const void*" : "void*");
                    } else if (paramType.IsString()) {
                        std::string cStrType = param.isConst ? "const char*" : "char*";
                        sig << cStrType << " " << paramName;
                        cArgs << paramName;
                        types << cStrType;
                    } else if (paramType.kind == TypeRef::Kind::Any) {
                        std::string ptrType = param.isConst ? "const void*" : "void*";
                        sig << ptrType << " " << paramName;
                        cArgs << paramName;
                        types << ptrType;
                    } else {
                        sig << EmitParamType(paramType, false, param.byVal, param.isConst) << paramName;
                        if (param.byVal) {
                            cArgs << paramName;
                            types << paramType.CppTypeName();
                        } else {
                            cArgs << "&" << paramName;
                            types << paramType.CppTypeName() << "*";
                        }
                    }
                }
            };

            auto emitLoader = [&]() {
                const bool absolute = isAbsoluteLibPath(libLiteral);

                EmitLine("#if defined(_WIN32)");
                auto tryOpenWin = [&](const std::string &path) {
                    if (path.empty()) {
                        EmitLine("if (!__qbc_lib_handle) __qbc_lib_handle = reinterpret_cast<void*>(GetModuleHandleA(nullptr));");
                    } else {
                        EmitLine("if (!__qbc_lib_handle) __qbc_lib_handle = reinterpret_cast<void*>(LoadLibraryA(\"" + EscapeCppStringLiteral(path) + "\"));");
                    }
                };
                if (symbol->isStaticLib || symbol->isCustomTypeLib) {
                    // STATIC/CUSTOMTYPE: the symbol is linked directly into the executable.
                    tryOpenWin({});
                } else if (symbol->isDynamicLib) {
                    // DYNAMIC: only attempt to load the named shared library.
                    tryOpenWin(libLiteral);
                    tryOpenWin(libLiteral + ".dll");
                    if (!absolute) {
                        tryOpenWin("./lib" + libBase + ".dll");
                    }
                } else {
                    // Default DECLARE LIBRARY: try dynamic names, then fall back to the executable.
                    tryOpenWin(libLiteral);
                    tryOpenWin(libLiteral + ".dll");
                    if (!absolute) {
                        tryOpenWin("./lib" + libBase + ".dll");
                    }
                    tryOpenWin({});
                }
                EmitLine("#else");
                auto tryOpenPosix = [&](const std::string &path) {
                    if (path.empty()) {
                        EmitLine("if (!__qbc_lib_handle) __qbc_lib_handle = dlopen(nullptr, RTLD_LAZY);");
                    } else {
                        EmitLine("if (!__qbc_lib_handle) __qbc_lib_handle = dlopen(\"" + EscapeCppStringLiteral(path) + "\", RTLD_LAZY);");
                    }
                };
                if (symbol->isStaticLib || symbol->isCustomTypeLib) {
                    // STATIC/CUSTOMTYPE: the symbol is linked directly into the executable.
                    tryOpenPosix({});
                } else if (symbol->isDynamicLib) {
                    // DYNAMIC: only attempt to load the named shared library.
                    tryOpenPosix(libLiteral);
                    tryOpenPosix(libLiteral + ".so");
                    tryOpenPosix(libLiteral + ".dylib");
                    tryOpenPosix(libLiteral + ".dll");
                    if (!absolute) {
                        tryOpenPosix("./lib" + libBase + ".so");
                        tryOpenPosix("./lib" + libBase + ".dylib");
                    }
                } else {
                    // Default DECLARE LIBRARY: try dynamic names, then fall back to the executable.
                    tryOpenPosix(libLiteral);
                    tryOpenPosix(libLiteral + ".so");
                    tryOpenPosix(libLiteral + ".dylib");
                    tryOpenPosix(libLiteral + ".dll");
                    if (!absolute) {
                        tryOpenPosix("./lib" + libBase + ".so");
                        tryOpenPosix("./lib" + libBase + ".dylib");
                    }
                    tryOpenPosix({});
                }
                EmitLine("#endif");
            };

            if (symbol->kind == SymbolKind::Sub) {
                if (subDefs.find(MangleSub(symbol->name)) != subDefs.end()) {
                    continue;
                }
                std::ostringstream sig;
                std::ostringstream cArgs;
                std::ostringstream types;
                emitParamLists(sig, cArgs, types);

                std::filesystem::path sourceDir = std::filesystem::path(symbol->declaredAt.file).parent_path();
                auto hasDynamicLib = [&]() -> bool {
                    if (symbol->libName.empty()) {
                        return false;
                    }
                    std::string libBase = symbol->libName;
                    if (QBX::String::BeginsWith(libBase, "./")) {
                        libBase = libBase.substr(2);
                    }
                    const bool absolute = isAbsoluteLibPath(symbol->libName);
                    std::vector<std::string> candidates = {symbol->libName, symbol->libName + ".so", symbol->libName + ".dylib", symbol->libName + ".dll"};
                    if (!absolute) {
                        candidates.push_back("./lib" + libBase + ".so");
                        candidates.push_back("./lib" + libBase + ".dylib");
                    }
                    for (const std::string &candidate : candidates) {
                        std::filesystem::path libPath = absolute ? std::filesystem::path(candidate) : sourceDir / candidate;
                        if (std::filesystem::exists(libPath))
                            return true;
                    }
                    return false;
                };
                auto findStaticLib = [&]() -> std::string {
                    std::string libBase = symbol->libName;
                    if (QBX::String::BeginsWith(libBase, "./"))
                        libBase = libBase.substr(2);
                    const bool absolute = isAbsoluteLibPath(symbol->libName);
                    std::vector<std::string> candidates = {symbol->libName, symbol->libName + ".a", symbol->libName + ".lib"};
                    if (!absolute)
                        candidates.push_back("./lib" + libBase + ".a");
                    for (const std::string &candidate : candidates) {
                        std::filesystem::path libPath = absolute ? std::filesystem::path(candidate) : sourceDir / candidate;
                        if (std::filesystem::exists(libPath))
                            return libPath.string();
                    }
                    return "";
                };
                bool wantsStatic = symbol->isStaticLib || symbol->isCustomTypeLib;
                if (!wantsStatic && !symbol->isDynamicLib) {
                    wantsStatic = !hasDynamicLib() && !findStaticLib().empty();
                }

                auto headerIt = externalHeaderForLib.find(symbol->libName);
                bool hasHeader = (headerIt != externalHeaderForLib.end());
                bool directCall = hasHeader || symbol->libName.empty() || wantsStatic;

                if (directCall) {
                    if (!hasHeader) {
                        const bool hasCppScope = (cSymbolName.find("::") != std::string::npos || cSymbolName.find('<') != std::string::npos);
                        if (!hasCppScope) {
                            if (symbol->isCdecl) {
                                EmitLine("extern \"C\" void " + cSymbolName + "(" + types.str() + ");");
                            } else if (!symbol->libName.empty() || (!symbol->isLibraryBlock && !symbol->aliasName.empty())) {
                                EmitLine("void " + cSymbolName + "(" + types.str() + ");");
                            }
                        }
                    }
                    EmitLine("void " + MangleSub(symbol->name) + "(" + sig.str() + ") {");
                    if (symbol->isCustomTypeLib && symbol->libName.empty() && !hasHeader) {
                        EmitLine("using __qbc_fn_t = void (*)(" + types.str() + ");");
                        EmitLine("auto __qbc_fn = reinterpret_cast<__qbc_fn_t>(reinterpret_cast<void*>(&" + cSymbolName + "));");
                        EmitLine("__qbc_fn(" + cArgs.str() + ");");
                    } else {
                        EmitLine(cSymbolName + "(" + cArgs.str() + ");");
                    }
                    EmitLine("}");
                    continue;
                }

                EmitLine("void " + MangleSub(symbol->name) + "(" + sig.str() + ") {");
                EmitLine("using __qbc_fn_t = void (*)(" + types.str() + ");");
                EmitLine("static void* __qbc_lib_handle = nullptr;");
                emitLoader();
                EmitLine("if (__qbc_lib_handle) {");
                EmitLine("#if defined(_WIN32)");
                EmitLine("auto __qbc_sym = GetProcAddress(reinterpret_cast<HMODULE>(__qbc_lib_handle), \"" + cSymbolLookupName + "\");");
                EmitLine("#else");
                EmitLine("void* __qbc_sym = dlsym(__qbc_lib_handle, \"" + cSymbolLookupName + "\");");
                EmitLine("#endif");
                EmitLine("if (__qbc_sym) {");
                EmitLine("auto __qbc_fn = reinterpret_cast<__qbc_fn_t>(__qbc_sym);");
                EmitLine("__qbc_fn(" + cArgs.str() + ");");
                EmitLine("}");
                EmitLine("}");
                EmitLine("}");
            } else if (symbol->kind == SymbolKind::Function) {
                TypeRef retType = symbol->type ? *symbol->type : TypeRef{};
                if (retType.kind == TypeRef::Kind::Unknown) {
                    retType = TypeRefValueFromSuffix(symbol->name);
                }
                if (functionDefs.find(MangleFunction(symbol->name, retType)) != functionDefs.end()) {
                    continue;
                }
                std::string returnType = retType.CppTypeName();
                std::ostringstream sig;
                std::ostringstream cArgs;
                std::ostringstream types;
                emitParamLists(sig, cArgs, types);

                std::filesystem::path sourceDir = std::filesystem::path(symbol->declaredAt.file).parent_path();
                auto hasDynamicLib = [&]() -> bool {
                    if (symbol->libName.empty())
                        return false;
                    std::string libBase = symbol->libName;
                    if (QBX::String::BeginsWith(libBase, "./"))
                        libBase = libBase.substr(2);
                    const bool absolute = isAbsoluteLibPath(symbol->libName);
                    std::vector<std::string> candidates = {symbol->libName, symbol->libName + ".so", symbol->libName + ".dylib", symbol->libName + ".dll"};
                    if (!absolute) {
                        candidates.push_back("./lib" + libBase + ".so");
                        candidates.push_back("./lib" + libBase + ".dylib");
                    }
                    for (const std::string &candidate : candidates) {
                        std::filesystem::path libPath = absolute ? std::filesystem::path(candidate) : sourceDir / candidate;
                        if (std::filesystem::exists(libPath))
                            return true;
                    }
                    return false;
                };
                auto findStaticLib = [&]() -> std::string {
                    std::string libBase = symbol->libName;
                    if (QBX::String::BeginsWith(libBase, "./"))
                        libBase = libBase.substr(2);
                    const bool absolute = isAbsoluteLibPath(symbol->libName);
                    std::vector<std::string> candidates = {symbol->libName, symbol->libName + ".a", symbol->libName + ".lib"};
                    if (!absolute)
                        candidates.push_back("./lib" + libBase + ".a");
                    for (const std::string &candidate : candidates) {
                        std::filesystem::path libPath = absolute ? std::filesystem::path(candidate) : sourceDir / candidate;
                        if (std::filesystem::exists(libPath))
                            return libPath.string();
                    }
                    return "";
                };
                bool wantsStatic = symbol->isStaticLib || symbol->isCustomTypeLib;
                if (!wantsStatic && !symbol->isDynamicLib) {
                    wantsStatic = !hasDynamicLib() && !findStaticLib().empty();
                }

                auto headerIt = externalHeaderForLib.find(symbol->libName);
                bool hasHeader = (headerIt != externalHeaderForLib.end());
                bool directCall = hasHeader || symbol->libName.empty() || wantsStatic;

                if (directCall) {
                    if (!hasHeader) {
                        const bool hasCppScope = (cSymbolName.find("::") != std::string::npos || cSymbolName.find('<') != std::string::npos);
                        if (!hasCppScope) {
                            if (symbol->isCdecl) {
                                EmitLine("extern \"C\" " + cReturnType + " " + cSymbolName + "(" + types.str() + ");");
                            } else if (!symbol->libName.empty() || (!symbol->isLibraryBlock && !symbol->aliasName.empty())) {
                                EmitLine(cReturnType + " " + cSymbolName + "(" + types.str() + ");");
                            }
                        }
                    }
                    EmitLine(returnType + " " + MangleFunction(symbol->name, retType) + "(" + sig.str() + ") {");

                    std::string invokePrefix;
                    if (symbol->isCustomTypeLib && symbol->libName.empty() && !hasHeader) {
                        EmitLine("using __qbc_fn_t = " + cReturnType + " (*)(" + types.str() + ");");
                        EmitLine("auto __qbc_fn = reinterpret_cast<__qbc_fn_t>(reinterpret_cast<void*>(&" + cSymbolName + "));");
                        invokePrefix = "__qbc_fn";
                    } else {
                        invokePrefix = cSymbolName;
                    }

                    if (retType.IsString()) {
                        EmitLine("return QBX::DString(reinterpret_cast<const char*>(" + invokePrefix + "(" + cArgs.str() + ")));");
                    } else if (retType.kind == TypeRef::Kind::Offset || retType.kind == TypeRef::Kind::UnsignedOffset) {
                        EmitLine("return reinterpret_cast<" + returnType + ">(" + invokePrefix + "(" + cArgs.str() + "));");
                    } else {
                        EmitLine("return static_cast<" + returnType + ">(" + invokePrefix + "(" + cArgs.str() + "));");
                    }
                    EmitLine("}");
                    continue;
                }

                EmitLine(returnType + " " + MangleFunction(symbol->name, retType) + "(" + sig.str() + ") {");
                EmitLine("using __qbc_fn_t = " + cReturnType + " (*)(" + types.str() + ");");
                EmitLine("static void* __qbc_lib_handle = nullptr;");
                emitLoader();
                EmitLine("if (__qbc_lib_handle) {");
                EmitLine("#if defined(_WIN32)");
                EmitLine("auto __qbc_sym = GetProcAddress(reinterpret_cast<HMODULE>(__qbc_lib_handle), \"" + cSymbolLookupName + "\");");
                EmitLine("#else");
                EmitLine("void* __qbc_sym = dlsym(__qbc_lib_handle, \"" + cSymbolLookupName + "\");");
                EmitLine("#endif");
                EmitLine("if (__qbc_sym) {");
                EmitLine("auto __qbc_fn = reinterpret_cast<__qbc_fn_t>(__qbc_sym);");
                if (retType.IsString()) {
                    EmitLine("return QBX::DString(__qbc_fn(" + cArgs.str() + "));");
                } else if (retType.kind == TypeRef::Kind::Offset || retType.kind == TypeRef::Kind::UnsignedOffset) {
                    EmitLine("return reinterpret_cast<" + returnType + ">(__qbc_fn(" + cArgs.str() + "));");
                } else {
                    EmitLine("return static_cast<" + returnType + ">(__qbc_fn(" + cArgs.str() + "));");
                }
                EmitLine("}");
                EmitLine("}");
                std::string defaultExpr = "{}";
                if (retType.IsString()) {
                    defaultExpr = "QBX::DString(\"\")";
                } else {
                    switch (retType.kind) {
                    case TypeRef::Kind::Integer:
                    case TypeRef::Kind::UnsignedInteger:
                        defaultExpr = "static_cast<int16_t>(0)";
                        break;
                    case TypeRef::Kind::Long:
                    case TypeRef::Kind::UnsignedLong:
                    case TypeRef::Kind::Bit:
                    case TypeRef::Kind::UnsignedBit:
                        defaultExpr = "static_cast<int32_t>(0)";
                        break;
                    case TypeRef::Kind::Integer64:
                    case TypeRef::Kind::UnsignedInteger64:
                    case TypeRef::Kind::Offset:
                    case TypeRef::Kind::UnsignedOffset:
                        defaultExpr = "static_cast<int64_t>(0)";
                        break;
                    case TypeRef::Kind::Single:
                        defaultExpr = "0.0f";
                        break;
                    case TypeRef::Kind::Double:
                    case TypeRef::Kind::Float:
                        defaultExpr = "0.0";
                        break;
                    default:
                        defaultExpr = "{}";
                        break;
                    }
                }
                EmitLine("return " + defaultExpr + ";");
                EmitLine("}");
            }
        }
    }

    inline void CodeGenerator::EmitClearVariables() {
        for (const auto &info : functionLocalVariables) {
            if (info.isParam || info.isStatic) {
                continue;
            }
            if (info.typeRef && info.typeRef->kind == TypeRef::Kind::FixedString) {
                EmitLine(info.name + " = " + info.type + "{};");
            } else {
                EmitLine(info.name + " = {};");
            }
        }
        if (symbols.RootScope()) {
            for (const Symbol *sym : symbols.RootScope()->AllSymbols()) {
                if (sym->kind == SymbolKind::Variable || sym->kind == SymbolKind::Array) {
                    if (sym->type) {
                        std::string varName = MangleVar(sym->name, *sym->type);
                        if (!sym->commonBlock.empty()) {
                            varName = "COMMON_" + QBX::String::ToUpperIdentifier(sym->commonBlock) + "::" + varName;
                        }
                        if (sym->type->kind == TypeRef::Kind::FixedString) {
                            EmitLine(varName + " = " + sym->type->CppTypeName() + "{};");
                        } else {
                            EmitLine(varName + " = {};");
                        }
                    }
                }
            }
        }
    }

    inline void CodeGenerator::EmitCommonSerializationHelpers(const TranslationUnit &tu) {
        struct OrderedCommonBlock {
            std::string blockName;
            std::vector<const Symbol *> symbols;
        };

        std::vector<OrderedCommonBlock> orderedBlocks;
        std::unordered_map<std::string, std::size_t> blockIndex;
        std::unordered_set<std::string> seenEntries;

        auto lookupCommonSymbol = [&](const DimDecl &decl) -> const Symbol * {
            if (!symbols.RootScope()) {
                return nullptr;
            }
            const SymbolKind prefKind = decl.dimensions.empty() ? SymbolKind::Variable : SymbolKind::Array;
            if (const Symbol *s = symbols.RootScope()->LookupLocal(decl.name, prefKind)) {
                return s;
            }
            return symbols.RootScope()->LookupLocal(decl.name);
        };

        std::function<void(const Stmt *)> walkStmt = [&](const Stmt *stmt) {
            if (!stmt) {
                return;
            }
            if (auto *common = dynamic_cast<const CommonStmt *>(stmt)) {
                const std::string rawBlock = common->blockName.empty() ? std::string("_BLANK") : common->blockName;
                const std::string blockKey = QBX::String::ToUpperIdentifier(rawBlock);
                auto [it, inserted] = blockIndex.emplace(blockKey, orderedBlocks.size());
                if (inserted) {
                    orderedBlocks.push_back(OrderedCommonBlock{blockKey, {}});
                }
                OrderedCommonBlock &target = orderedBlocks[it->second];
                for (const DimDecl &decl : common->vars) {
                    const Symbol *sym = lookupCommonSymbol(decl);
                    if (!sym || sym->commonBlock.empty() || !sym->type) {
                        continue;
                    }
                    const std::string dedupKey = blockKey + "::" + CanonicalSymbolName(sym->name);
                    if (seenEntries.insert(dedupKey).second) {
                        target.symbols.push_back(sym);
                    }
                }
                return;
            }
            if (auto *block = dynamic_cast<const BlockStmt *>(stmt)) {
                for (const StmtPtr &s : block->body) {
                    walkStmt(s.get());
                }
            } else if (auto *sub = dynamic_cast<const SubDefStmt *>(stmt)) {
                walkStmt(sub->body.get());
            } else if (auto *fn = dynamic_cast<const FunctionDefStmt *>(stmt)) {
                walkStmt(fn->body.get());
            } else if (auto *ifStmt = dynamic_cast<const IfStmt *>(stmt)) {
                for (const auto &branch : ifStmt->branches) {
                    walkStmt(branch.body.get());
                }
            } else if (auto *select = dynamic_cast<const SelectStmt *>(stmt)) {
                for (const auto &c : select->cases) {
                    walkStmt(c.body.get());
                }
            } else if (auto *forStmt = dynamic_cast<const ForStmt *>(stmt)) {
                walkStmt(forStmt->body.get());
            } else if (auto *whileStmt = dynamic_cast<const WhileStmt *>(stmt)) {
                walkStmt(whileStmt->body.get());
            } else if (auto *doStmt = dynamic_cast<const DoLoopStmt *>(stmt)) {
                walkStmt(doStmt->body.get());
            }
        };
        for (const StmtPtr &stmt : tu.statements) {
            walkStmt(stmt.get());
        }

        EmitLine("static void QBC_SerializeCommonBlocks(std::vector<uint8_t> &__out) {");
        if (orderedBlocks.empty()) {
            EmitLine("(void)__out;");
            EmitLine("}");
        } else {
            EmitLine("std::vector<std::pair<std::string, std::vector<std::vector<uint8_t>>>> __blocks;");
            for (const OrderedCommonBlock &blk : orderedBlocks) {
                if (blk.symbols.empty()) {
                    continue;
                }
                EmitLine("{");
                EmitLine("std::vector<std::vector<uint8_t>> __entries;");
                for (const Symbol *sym : blk.symbols) {
                    const std::string qualifiedVar = MangleVar(sym->name, *sym->type, sym->commonBlock);
                    EmitLine("{ std::vector<uint8_t> __e; QBX::System::CommonIO::WriteAny(__e, " + qualifiedVar + "); __entries.push_back(std::move(__e)); }");
                }
                EmitLine("__blocks.emplace_back(\"" + EscapeCppStringLiteral(blk.blockName) + "\", std::move(__entries));");
                EmitLine("}");
            }
            EmitLine("QBX::System::CommonIO::SerializeBlocks(__out, __blocks);");
            EmitLine("}");
        }

        EmitLine("static void QBC_DeserializeCommonBlocks(const uint8_t *__data, std::size_t __size) {");
        if (orderedBlocks.empty()) {
            EmitLine("(void)__data;");
            EmitLine("(void)__size;");
            EmitLine("}");
        } else {
            EmitLine("auto __blocks = QBX::System::CommonIO::DeserializeBlocks(__data, __size);");
            for (const OrderedCommonBlock &blk : orderedBlocks) {
                if (blk.symbols.empty()) {
                    continue;
                }
                EmitLine("if (auto __it = __blocks.find(\"" + EscapeCppStringLiteral(blk.blockName) + "\"); __it != __blocks.end()) {");
                for (std::size_t idx = 0; idx < blk.symbols.size(); ++idx) {
                    const Symbol *sym = blk.symbols[idx];
                    const std::string qualifiedVar = MangleVar(sym->name, *sym->type, sym->commonBlock);
                    EmitLine("QBX::System::CommonIO::ReadEntry(__it->second, " + std::to_string(idx) + "u, " + qualifiedVar + ");");
                }
                EmitLine("}");
            }
            EmitLine("}");
        }
    }

    inline void CodeGenerator::EmitMainWrapper() {

        EmitLine("void qbx_main() {");
        stmtIdCounter = 0;
        EmitLine("QBC_RESUME_VARS();");
        EmitLine("QBC_MAIN_INIT(" + std::to_string(opts.metadata ? opts.metadata->consoleMode : 0) + ", " +
                 (opts.metadata && opts.metadata->screenHidden ? "true" : "false") + ");");
        EmitLine("QBX::System::RegisterCommonHandlers(&QBC_SerializeCommonBlocks, &QBC_DeserializeCommonBlocks);");
        EmitLine("QBX::System::LoadChainCommon();");
        if (opts.metadata && opts.metadata->resizeMode >= 0) {
            EmitLine("QBX::Graphics::SetResizeMode(" + std::to_string(opts.metadata->resizeMode) + ");");
        }
        if (hasEmittedExeIcon) {
            EmitLine("QBX::Graphics::RegisterDefaultIcon(__qbc_exeicon_bytes, __qbc_exeicon_bytes_SIZE);");
        }
        if (hasGlSub) {
            EmitLine("QBX::Gl::RegisterSubGl(&SUB__GL);");
        }
    }

    inline void CodeGenerator::EmitEpilogue() {
        EmitLine("QBC_STMT_LABEL(" + std::to_string(stmtIdCounter + 1) + ");");
        EmitLine("QBX::System::End();");
        EmitLine("break;");
        EmitResumeDispatch(stmtIdCounter + 1, true);
        EmitLine("}");
    }

    inline void CodeGenerator::EmitResumeDispatch(int64_t maxStmtId, bool isMainModule) {
        std::vector<std::pair<int32_t, std::string>> handlers;
        handlers.reserve(errorHandlerIds.size());
        for (const auto &entry : errorHandlerIds) {
            handlers.push_back(std::make_pair(entry.second, entry.first));
        }
        std::sort(handlers.begin(), handlers.end(), [](const auto &a, const auto &b) { return a.first < b.first; });

        EmitLine("__qbc_resume_dispatch: ;");
        EmitLine("switch (__qbc_resume_stmt) {");
        {
            for (int64_t i = 1; i <= maxStmtId; ++i) {
                EmitLine("case " + std::to_string(i) + ": goto __qbc_stmt_" + std::to_string(i) + ";");
            }
            for (const auto &entry : handlers) {
                if (currentProcLabels.find(entry.second) != currentProcLabels.end()) {
                    EmitLine("case -" + std::to_string(entry.first) + ": goto " + MangleLabel(entry.second) + ";");
                }
            }
            EmitLine("default: QBX::Error::AbortUnhandled();");
        }
        EmitLine("}");
        EmitLine("} catch (const QBX::ResumeException& __qbc_e) {");
        EmitLine("switch (__qbc_e.labelId) {");
        for (const std::string &labelName : currentProcLabels) {
            auto it = errorHandlerIds.find(labelName);
            if (it != errorHandlerIds.end()) {
                EmitLine("case " + std::to_string(it->second) + ": __qbc_resume_stmt = -" + std::to_string(it->second) + "; continue;");
            }
        }
        EmitLine("default: throw;");
        EmitLine("}");
        if (isMainModule) {
            EmitLine("} catch (const QBX::System::RunRestartException& __qbc_run_e) {");
            EmitLine("QBX::IO::CloseAll();");
            EmitLine("QBX::DataStore::Restore(0);");
            EmitLine("QBX::Error::Reset();");
            EmitLine("QBX::Random::Reset();");
            EmitLine("QBX::UEvent::Initialize();");
            EmitClearVariables();
            EmitLine("if (__qbc_run_e.targetLabelId == 0) {");
            EmitLine("__qbc_resume_stmt = 0;");
            EmitLine("} else {");
            EmitLine("__qbc_resume_stmt = -__qbc_run_e.targetLabelId;");
            EmitLine("}");
            EmitLine("continue;");
            EmitLine("}");
        } else {
            EmitLine("}");
        }
        EmitLine("}");
    }

    inline int64_t CodeGenerator::EnsureErrorHandlerId(std::string_view label) {
        std::string key(label);
        auto it = errorHandlerIds.find(key);
        if (it != errorHandlerIds.end()) {
            return it->second;
        }
        int32_t id = nextErrorHandlerId++;
        errorHandlerIds[key] = id;
        return id;
    }

    inline void CodeGenerator::CollectErrorHandlerIds(const TranslationUnit &tu) {
        for (const StmtPtr &stmt : tu.statements) {
            if (stmt) {
                CollectErrorHandlerIdsFromStmt(*stmt);
            }
        }
    }

    inline void CodeGenerator::CollectErrorHandlerIdsFromStmt(const Stmt &stmt) {
        if (auto *oe = dynamic_cast<const OnErrorStmt *>(&stmt)) {
            if ((oe->mode == OnErrorStmt::Mode::GotoLabel || oe->mode == OnErrorStmt::Mode::NewHandler) && oe->label.has_value()) {
                EnsureErrorHandlerId(oe->label.value());
            }
            return;
        }

        if (auto *run = dynamic_cast<const RunStmt *>(&stmt)) {
            if (run->lineNumber.has_value()) {
                EnsureErrorHandlerId(run->lineNumber.value());
            }
            return;
        }

        if (auto *lbl = dynamic_cast<const LabelStmt *>(&stmt)) {
            EnsureErrorHandlerId(lbl->label);
            return;
        }

        if (auto *block = dynamic_cast<const BlockStmt *>(&stmt)) {
            for (const StmtPtr &s : block->body) {
                if (s) {
                    CollectErrorHandlerIdsFromStmt(*s);
                }
            }
            return;
        }

        if (auto *ifStmt = dynamic_cast<const IfStmt *>(&stmt)) {
            for (const IfBranch &branch : ifStmt->branches) {
                if (branch.body) {
                    CollectErrorHandlerIdsFromStmt(*branch.body);
                }
            }
            return;
        }

        if (auto *sel = dynamic_cast<const SelectStmt *>(&stmt)) {
            for (const CaseClause &clause : sel->cases) {
                if (clause.body) {
                    CollectErrorHandlerIdsFromStmt(*clause.body);
                }
            }
            return;
        }

        if (auto *forStmt = dynamic_cast<const ForStmt *>(&stmt)) {
            if (forStmt->body) {
                CollectErrorHandlerIdsFromStmt(*forStmt->body);
            }
            return;
        }

        if (auto *doLoop = dynamic_cast<const DoLoopStmt *>(&stmt)) {
            if (doLoop->body) {
                CollectErrorHandlerIdsFromStmt(*doLoop->body);
            }
            return;
        }

        if (auto *whl = dynamic_cast<const WhileStmt *>(&stmt)) {
            if (whl->body) {
                CollectErrorHandlerIdsFromStmt(*whl->body);
            }
            return;
        }

        if (auto *sub = dynamic_cast<const SubDefStmt *>(&stmt)) {
            if (sub->body) {
                CollectErrorHandlerIdsFromStmt(*sub->body);
            }
            return;
        }

        if (auto *fn = dynamic_cast<const FunctionDefStmt *>(&stmt)) {
            if (fn->body) {
                CollectErrorHandlerIdsFromStmt(*fn->body);
            }
            return;
        }
    }

    inline void CodeGenerator::BuildErrorHandlerBlocks(const TranslationUnit &tu) {
        errorHandlerBlocks.clear();

        struct LabelLoc {
            const std::vector<StmtPtr> *stmts;
            std::size_t index;
        };

        std::unordered_map<std::string, LabelLoc> labelIndex;
        std::function<void(const std::vector<StmtPtr> &)> scanForLabels;
        scanForLabels = [&](const std::vector<StmtPtr> &stmts) {
            for (std::size_t i = 0; i < stmts.size(); ++i) {
                const StmtPtr &stmt = stmts[i];
                if (!stmt)
                    continue;
                if (auto *label = dynamic_cast<const LabelStmt *>(stmt.get())) {
                    if (labelIndex.find(label->label) == labelIndex.end()) {
                        labelIndex[label->label] = {&stmts, i};
                    }
                }
            }
        };
        scanForLabels(tu.statements);
        for (const StmtPtr &topStmt : tu.statements) {
            if (!topStmt)
                continue;
            const std::vector<StmtPtr> *body = nullptr;
            if (auto *sub = dynamic_cast<const SubDefStmt *>(topStmt.get())) {
                if (sub->body)
                    if (auto *blk = dynamic_cast<const BlockStmt *>(sub->body.get()))
                        body = &blk->body;
            } else if (auto *fn = dynamic_cast<const FunctionDefStmt *>(topStmt.get())) {
                if (fn->body)
                    if (auto *blk = dynamic_cast<const BlockStmt *>(fn->body.get()))
                        body = &blk->body;
            }
            if (body)
                scanForLabels(*body);
        }

        for (const auto &entry : errorHandlerIds) {
            const std::string &labelName = entry.first;
            int32_t handlerId = entry.second;
            auto it = labelIndex.find(labelName);
            if (it == labelIndex.end())
                continue;
            const std::vector<StmtPtr> &stmts = *it->second.stmts;
            std::size_t startIndex = it->second.index + 1; // start AFTER the label
            std::vector<const Stmt *> block;
            for (std::size_t i = startIndex; i < stmts.size(); ++i) {
                const StmtPtr &stmt = stmts[i];
                if (!stmt)
                    continue;
                if (dynamic_cast<const SubDefStmt *>(stmt.get()) || dynamic_cast<const FunctionDefStmt *>(stmt.get()))
                    break;
                block.push_back(stmt.get());
                if (dynamic_cast<const ResumeStmt *>(stmt.get()) || dynamic_cast<const EndStmt *>(stmt.get()) || dynamic_cast<const SystemStmt *>(stmt.get()) ||
                    dynamic_cast<const GotoStmt *>(stmt.get()))
                    break;
            }
            if (!block.empty()) {
                errorHandlerBlocks[handlerId] = std::move(block);
            }
        }
    }

    inline void CodeGenerator::EmitErrorHandlerThunks(const TranslationUnit &tu) {
        if (errorHandlerIds.empty()) {
            EmitLine("static int64_t QBC_GlobalErrorDispatch(int64_t labelId) { (void)labelId; return 0; }");
            return;
        }

        std::vector<std::pair<int32_t, std::string>> handlers;
        for (const auto &entry : errorHandlerIds) {
            handlers.push_back(std::make_pair(entry.second, entry.first));
        }
        std::sort(handlers.begin(), handlers.end(), [](const auto &a, const auto &b) { return a.first < b.first; });

        EmitLine("static int64_t QBC_GlobalErrorDispatch(int64_t labelId) {");
        EmitLine("QBC_RESUME_VARS();");

        functionForLoopTemporaries.clear();
        currentProcForTempCount = 0;
        forLoopGenIndex = 0;
        functionLocalVariables.clear();
        functionSelectCaseTemporaries.clear();
        currentProcSelectGenIndex = 0;
        currentProcLabels.clear();

        for (const StmtPtr &stmt : tu.statements) {
            if (stmt && !dynamic_cast<const SubDefStmt *>(stmt.get()) && !dynamic_cast<const FunctionDefStmt *>(stmt.get())) {
                CollectLabels(*stmt);
                CollectForLoopTemperies(*stmt);
                CollectLocalVariables(*stmt);
                CollectSelectCaseTemps(*stmt);
            }
        }
        EmitForLoopTempPrologue();
        EmitLocalVariablePrologue();
        EmitSelectCaseTempPrologue();
        forLoopGenIndex = 0;
        currentProcSelectGenIndex = 0;

        EmitLine("switch (labelId) {");
        for (const auto &entry : handlers) {
            if (currentProcLabels.find(entry.second) != currentProcLabels.end()) {
                EmitLine("case " + std::to_string(entry.first) + ": goto " + MangleLabel(entry.second) + ";");
            }
        }
        EmitLine("default: return 0;");
        EmitLine("}");

        bool oldThunk = inErrorHandlerThunk;
        inErrorHandlerThunk = true;
        for (const StmtPtr &stmt : tu.statements) {
            if (stmt && !dynamic_cast<const SubDefStmt *>(stmt.get()) && !dynamic_cast<const FunctionDefStmt *>(stmt.get())) {
                GenStmt(*stmt);
            }
        }
        inErrorHandlerThunk = oldThunk;

        EmitLine("return 0;");
        EmitLine("}");
    }

    inline void CodeGenerator::CollectTimerLabels(const TranslationUnit &tu) {
        timerLabels.clear();
        std::function<void(const std::vector<StmtPtr> &)> scanForTimers;
        scanForTimers = [&](const std::vector<StmtPtr> &stmts) {
            for (const auto &stmt : stmts) {
                if (!stmt)
                    continue;
                if (auto *onGoto = dynamic_cast<const OnGotoStmt *>(stmt.get())) {
                    if (onGoto->isGosub && onGoto->selector && onGoto->selector->NodeKind() == "Call") {
                        auto *call = dynamic_cast<const CallExpr *>(onGoto->selector.get());
                        if (call && call->builtinId == BuiltinId::Timer && !onGoto->targets.empty()) {
                            timerLabels.push_back(onGoto->targets[0]);
                        }
                    }
                } else if (auto *block = dynamic_cast<const BlockStmt *>(stmt.get())) {
                    scanForTimers(block->body);
                } else if (auto *ifStmt = dynamic_cast<const IfStmt *>(stmt.get())) {
                    for (const auto &branch : ifStmt->branches) {
                        if (branch.body) {
                            if (auto *bBlock = dynamic_cast<const BlockStmt *>(branch.body.get())) {
                                scanForTimers(bBlock->body);
                            }
                        }
                    }
                } else if (auto *doLoop = dynamic_cast<const DoLoopStmt *>(stmt.get())) {
                    if (doLoop->body) {
                        if (auto *bBlock = dynamic_cast<const BlockStmt *>(doLoop->body.get())) {
                            scanForTimers(bBlock->body);
                        }
                    }
                } else if (auto *forStmt = dynamic_cast<const ForStmt *>(stmt.get())) {
                    if (forStmt->body) {
                        if (auto *bBlock = dynamic_cast<const BlockStmt *>(forStmt->body.get())) {
                            scanForTimers(bBlock->body);
                        }
                    }
                } else if (auto *whileStmt = dynamic_cast<const WhileStmt *>(stmt.get())) {
                    if (whileStmt->body) {
                        if (auto *bBlock = dynamic_cast<const BlockStmt *>(whileStmt->body.get())) {
                            scanForTimers(bBlock->body);
                        }
                    }
                } else if (auto *selectStmt = dynamic_cast<const SelectStmt *>(stmt.get())) {
                    for (const auto &caseBlock : selectStmt->cases) {
                        if (caseBlock.body) {
                            if (auto *bBlock = dynamic_cast<const BlockStmt *>(caseBlock.body.get())) {
                                scanForTimers(bBlock->body);
                            }
                        }
                    }
                }
            }
        };
        scanForTimers(tu.statements);
        for (const StmtPtr &topStmt : tu.statements) {
            if (!topStmt)
                continue;
            const std::vector<StmtPtr> *body = nullptr;
            if (auto *sub = dynamic_cast<const SubDefStmt *>(topStmt.get())) {
                if (sub->body)
                    if (auto *blk = dynamic_cast<const BlockStmt *>(sub->body.get()))
                        body = &blk->body;
            } else if (auto *fn = dynamic_cast<const FunctionDefStmt *>(topStmt.get())) {
                if (fn->body)
                    if (auto *blk = dynamic_cast<const BlockStmt *>(fn->body.get()))
                        body = &blk->body;
            }
            if (body)
                scanForTimers(*body);
        }
    }

    inline void CodeGenerator::EmitTimerHandlerThunks(const TranslationUnit &tu) {
        if (timerLabels.empty())
            return;

        for (const auto &label : timerLabels) {
            EmitLine("static int64_t __qbc_timer_handler_" + MangleLabel(label) + "() {");
            EmitLine("QBC_RESUME_VARS();");

            functionForLoopTemporaries.clear();
            currentProcForTempCount = 0;
            forLoopGenIndex = 0;
            functionLocalVariables.clear();
            functionSelectCaseTemporaries.clear();
            currentProcSelectGenIndex = 0;
            currentProcLabels.clear();

            for (const StmtPtr &stmt : tu.statements) {
                if (stmt && !dynamic_cast<const SubDefStmt *>(stmt.get()) && !dynamic_cast<const FunctionDefStmt *>(stmt.get())) {
                    CollectLabels(*stmt);
                    CollectForLoopTemperies(*stmt);
                    CollectLocalVariables(*stmt);
                    CollectSelectCaseTemps(*stmt);
                }
            }
            EmitForLoopTempPrologue();
            EmitLocalVariablePrologue();
            EmitSelectCaseTempPrologue();
            forLoopGenIndex = 0;
            currentProcSelectGenIndex = 0;

            EmitLine("goto " + MangleLabel(label) + ";");

            bool oldThunk = inTimerHandlerThunk;
            inTimerHandlerThunk = true;
            for (const StmtPtr &stmt : tu.statements) {
                if (stmt && !dynamic_cast<const SubDefStmt *>(stmt.get()) && !dynamic_cast<const FunctionDefStmt *>(stmt.get())) {
                    GenStmt(*stmt);
                }
            }
            inTimerHandlerThunk = oldThunk;

            EmitLine("return 0;");
            EmitLine("}");
        }
    }

    inline void CodeGenerator::CollectEventLabels(const TranslationUnit &tu, OnEventStmt::EventType eventType, std::vector<std::string> &outLabels) {
        outLabels.clear();
        std::function<void(const std::vector<StmtPtr> &)> scanForEvents;
        scanForEvents = [&](const std::vector<StmtPtr> &stmts) {
            for (const auto &stmt : stmts) {
                if (!stmt)
                    continue;
                if (auto *onEvent = dynamic_cast<const OnEventStmt *>(stmt.get())) {
                    if (onEvent->eventType == eventType && !onEvent->label.empty() && onEvent->label != "0") {
                        if (std::find(outLabels.begin(), outLabels.end(), onEvent->label) == outLabels.end()) {
                            outLabels.push_back(onEvent->label);
                        }
                    }
                } else if (auto *block = dynamic_cast<const BlockStmt *>(stmt.get())) {
                    scanForEvents(block->body);
                } else if (auto *ifStmt = dynamic_cast<const IfStmt *>(stmt.get())) {
                    for (const auto &branch : ifStmt->branches) {
                        if (branch.body) {
                            if (auto *bBlock = dynamic_cast<const BlockStmt *>(branch.body.get())) {
                                scanForEvents(bBlock->body);
                            }
                        }
                    }
                } else if (auto *doLoop = dynamic_cast<const DoLoopStmt *>(stmt.get())) {
                    if (doLoop->body) {
                        if (auto *bBlock = dynamic_cast<const BlockStmt *>(doLoop->body.get())) {
                            scanForEvents(bBlock->body);
                        }
                    }
                } else if (auto *forStmt = dynamic_cast<const ForStmt *>(stmt.get())) {
                    if (forStmt->body) {
                        if (auto *bBlock = dynamic_cast<const BlockStmt *>(forStmt->body.get())) {
                            scanForEvents(bBlock->body);
                        }
                    }
                } else if (auto *whileStmt = dynamic_cast<const WhileStmt *>(stmt.get())) {
                    if (whileStmt->body) {
                        if (auto *bBlock = dynamic_cast<const BlockStmt *>(whileStmt->body.get())) {
                            scanForEvents(bBlock->body);
                        }
                    }
                } else if (auto *selectStmt = dynamic_cast<const SelectStmt *>(stmt.get())) {
                    for (const auto &caseBlock : selectStmt->cases) {
                        if (caseBlock.body) {
                            if (auto *bBlock = dynamic_cast<const BlockStmt *>(caseBlock.body.get())) {
                                scanForEvents(bBlock->body);
                            }
                        }
                    }
                }
            }
        };
        scanForEvents(tu.statements);
        for (const StmtPtr &topStmt : tu.statements) {
            if (!topStmt)
                continue;
            const std::vector<StmtPtr> *body = nullptr;
            if (auto *sub = dynamic_cast<const SubDefStmt *>(topStmt.get())) {
                if (sub->body)
                    if (auto *blk = dynamic_cast<const BlockStmt *>(sub->body.get()))
                        body = &blk->body;
            } else if (auto *fn = dynamic_cast<const FunctionDefStmt *>(topStmt.get())) {
                if (fn->body)
                    if (auto *blk = dynamic_cast<const BlockStmt *>(fn->body.get()))
                        body = &blk->body;
            }
            if (body)
                scanForEvents(*body);
        }
    }

    inline void CodeGenerator::EmitEventHandlerThunks(const TranslationUnit &tu, const std::vector<std::string> &labels, std::string_view prefix,
                                                      bool &inThunkFlag) {
        if (labels.empty())
            return;

        for (const auto &label : labels) {
            EmitLine("static int64_t " + std::string(prefix) + MangleLabel(label) + "() {");
            EmitLine("QBC_RESUME_VARS();");

            functionForLoopTemporaries.clear();
            currentProcForTempCount = 0;
            forLoopGenIndex = 0;
            functionLocalVariables.clear();
            functionSelectCaseTemporaries.clear();
            currentProcSelectGenIndex = 0;
            currentProcLabels.clear();

            for (const StmtPtr &stmt : tu.statements) {
                if (stmt && !dynamic_cast<const SubDefStmt *>(stmt.get()) && !dynamic_cast<const FunctionDefStmt *>(stmt.get())) {
                    CollectLabels(*stmt);
                    CollectForLoopTemperies(*stmt);
                    CollectLocalVariables(*stmt);
                    CollectSelectCaseTemps(*stmt);
                }
            }
            EmitForLoopTempPrologue();
            EmitLocalVariablePrologue();
            EmitSelectCaseTempPrologue();
            forLoopGenIndex = 0;
            currentProcSelectGenIndex = 0;

            EmitLine("goto " + MangleLabel(label) + ";");

            bool oldThunk = inThunkFlag;
            inThunkFlag = true;
            for (const StmtPtr &stmt : tu.statements) {
                if (stmt && !dynamic_cast<const SubDefStmt *>(stmt.get()) && !dynamic_cast<const FunctionDefStmt *>(stmt.get())) {
                    GenStmt(*stmt);
                }
            }
            inThunkFlag = oldThunk;

            EmitLine("return 0;");
            EmitLine("}");
        }
    }

    inline bool CodeGenerator::ProcBodyHasLocalError(const Stmt *body) const {
        if (!body) {
            return false;
        }
        if (auto *oe = dynamic_cast<const OnErrorStmt *>(body)) {
            return oe->isLocal;
        }
        if (auto *blk = dynamic_cast<const BlockStmt *>(body)) {
            for (const StmtPtr &s : blk->body) {
                if (s && ProcBodyHasLocalError(s.get())) {
                    return true;
                }
            }
            return false;
        }
        // Check any child statements (IF/WHILE/FOR/etc. bodies).
        if (auto *ifst = dynamic_cast<const IfStmt *>(body)) {
            for (const IfBranch &branch : ifst->branches) {
                if (ProcBodyHasLocalError(branch.body.get())) {
                    return true;
                }
            }
            return false;
        }
        if (auto *wh = dynamic_cast<const WhileStmt *>(body)) {
            return ProcBodyHasLocalError(wh->body.get());
        }
        if (auto *fl = dynamic_cast<const ForStmt *>(body)) {
            return ProcBodyHasLocalError(fl->body.get());
        }
        if (auto *dl = dynamic_cast<const DoLoopStmt *>(body)) {
            return ProcBodyHasLocalError(dl->body.get());
        }
        return false;
    }

    inline SourceLocation CodeGenerator::EffectiveLocation(const SourceLocation &loc) const {
        if (loc.file.empty()) {
            return SourceLocation{sourcePath, loc.line, loc.col};
        }
        return loc;
    }

    inline void CodeGenerator::GenLock(const LockStmt &stmt) {
        std::string handle = GenExpr(*stmt.fileNumber);
        std::string start = stmt.startRecord ? GenExpr(*stmt.startRecord) : "0";
        std::string end = stmt.endRecord ? GenExpr(*stmt.endRecord) : "0";
        if (stmt.isUnlock) {
            EmitLine("QBX::IO::Unlock(static_cast<int64_t>(" + handle + "), static_cast<int64_t>(" + start + "), static_cast<int64_t>(" + end + "));");
        } else {
            EmitLine("QBX::IO::Lock(static_cast<int64_t>(" + handle + "), static_cast<int64_t>(" + start + "), static_cast<int64_t>(" + end + "));");
        }
    }

    inline void CodeGenerator::GenKey(const KeyStmt &stmt) {
        (void)stmt;
        // TODO: Implement KEY
    }

    inline void CodeGenerator::GenOnEvent(const OnEventStmt &stmt) {
        if (stmt.eventType == OnEventStmt::EventType::Signal) {
            std::string sigStr = stmt.n ? GenExpr(*stmt.n) : "1";
            if (stmt.label == "0" || stmt.label.empty()) {
                EmitLine("QBX::Signal::SetHandlerAddress(static_cast<int64_t>(" + sigStr + "), nullptr);");
            } else {
                EmitLine("QBX::Signal::SetHandlerAddress(static_cast<int64_t>(" + sigStr + "), __qbc_signal_handler_" + MangleLabel(stmt.label) + ");");
            }
            return;
        }
        if (stmt.eventType == OnEventStmt::EventType::UEvent) {
            std::string channelStr = stmt.n ? GenExpr(*stmt.n) : "1";
            if (stmt.label == "0" || stmt.label.empty()) {
                EmitLine("QBX::UEvent::SetHandlerAddress(static_cast<int64_t>(" + channelStr + "), nullptr);");
            } else {
                EmitLine("QBX::UEvent::SetHandlerAddress(static_cast<int64_t>(" + channelStr + "), __qbc_uevent_handler_" + MangleLabel(stmt.label) + ");");
            }
            return;
        }
        if (stmt.eventType == OnEventStmt::EventType::Pen || stmt.eventType == OnEventStmt::EventType::Com) {
            if (stmt.n) {
                EmitLine("static_cast<void>(" + GenExpr(*stmt.n) + ");");
            }
            EmitLine("QBX::Error::Raise(QBX::Error::Code::FeatureRemoved);");
            return;
        }
        if (stmt.eventType == OnEventStmt::EventType::Strig) {
            std::string idxStr = stmt.n ? GenExpr(*stmt.n) : "0";
            if (stmt.label == "0" || stmt.label.empty()) {
                EmitLine("QBX::Input::SetStrigHandler(static_cast<int32_t>(" + idxStr + "), nullptr);");
            } else {
                EmitLine("QBX::Input::SetStrigHandler(static_cast<int32_t>(" + idxStr + "), __qbc_strig_handler_" + MangleLabel(stmt.label) + ");");
            }
            return;
        }
        if (stmt.eventType == OnEventStmt::EventType::Key || stmt.eventType == OnEventStmt::EventType::Play) {
            if (stmt.n) {
                EmitLine("static_cast<void>(" + GenExpr(*stmt.n) + ");");
            }
            EmitLine("QBX::Error::Raise(QBX::Error::Code::FeatureUnavailable);");
            return;
        }
    }

    inline void CodeGenerator::GenStmt(const Stmt &stmt) {
        // Only runtime-producing statements get a sequencing label and error-dispatch epilogue.
        // Compile-time-only statements (CONST, TYPE, metacommands, OPTION BASE) emit no C++ code
        // and must be excluded to avoid generating thousands of empty error-check blocks from
        // included header files.
        // BlockStmt is also excluded from line directives: it is a purely structural container
        // and each child handles its own #line through recursive GenStmt calls.
        const bool isCompileTimeOnly =
            dynamic_cast<const ConstStmt *>(&stmt) || dynamic_cast<const MetaStmt *>(&stmt) || dynamic_cast<const OptionBaseStmt *>(&stmt) ||
            dynamic_cast<const TypeDefStmt *>(&stmt) || dynamic_cast<const EnumDefStmt *>(&stmt) || dynamic_cast<const DataStmt *>(&stmt) ||
            dynamic_cast<const DefTypeStmt *>(&stmt) || dynamic_cast<const SharedStmt *>(&stmt) || dynamic_cast<const CommonStmt *>(&stmt);
        const bool checkingEnabled = opts.metadata ? opts.metadata->CheckingAt(EffectiveLocation(stmt.location)) : true;
        const bool isAssertNoop = dynamic_cast<const AssertStmt *>(&stmt) != nullptr && (!opts.metadata || !opts.metadata->assertsEnabled || !checkingEnabled);
        const bool suppressLineDirective = isCompileTimeOnly || isAssertNoop || dynamic_cast<const BlockStmt *>(&stmt) != nullptr;
        if (!suppressLineDirective) {
            EmitLineDirective(stmt.location);
        }

        int64_t stmtId = 0;
        if (!isCompileTimeOnly && !isAssertNoop && !dynamic_cast<const BlockStmt *>(&stmt) && !dynamic_cast<const SubDefStmt *>(&stmt) &&
            !dynamic_cast<const FunctionDefStmt *>(&stmt) && !dynamic_cast<const LabelStmt *>(&stmt)) {
            stmtId = ++stmtIdCounter;
            currentStmtId = stmtId;
            EmitLine("QBC_STMT_LABEL(" + std::to_string(stmtId) + ");");
        }

        // When $ERRORLOCATION is enabled, update the current source line before each
        // runtime statement. This makes _ERRORLINE accurate even for errors that are
        // raised inside a statement and not caught until later.
        if (stmtId != 0 && opts.metadata && opts.metadata->errorLocationEnabled) {
            const std::string includedFile = stmt.location.file.empty() ? sourcePath : stmt.location.file;
            const int32_t sourceLine = stmt.location.line > 0 ? stmt.location.line : 0;
            EmitLine("QBX::Error::SetLineInfo(" + std::to_string(sourceLine) + ", \"" + EscapeCppStringLiteral(includedFile) + "\", \"" +
                     EscapeCppStringLiteral(sourcePath) + "\");");
        }

        // FOR loop: temporaries already emitted at function scope (two-pass).
        // Use pre-emitted step/limit vars and keep scope wrapper for label re-entry.
        if (auto *forStmt = dynamic_cast<const ForStmt *>(&stmt)) {
            VariableExpr loopVarExpr;
            loopVarExpr.location = forStmt->location;
            loopVarExpr.name = forStmt->var;

            // Since semantic analysis pops scopes after analysis, symbol lookup may not find
            // function-local variables. Prefer collected local variables from two-pass.
            TypeRef loopVarType = forStmt->varType ? *forStmt->varType : TypeRefValueFromSuffix(forStmt->var);
            std::string expectedLoopVar = MangleVar(forStmt->var, loopVarType);
            auto collectedIt = std::find_if(functionLocalVariables.begin(), functionLocalVariables.end(),
                                            [&](const LocalVarInfo &info) { return info.name == expectedLoopVar; });

            std::string loopVar;
            if (collectedIt != functionLocalVariables.end()) {
                loopVar = collectedIt->name;
            } else {
                // Try symbol lookup (works for module-level variables)
                Symbol *loopVarSymbol = symbols.Lookup(forStmt->var, SymbolKind::Variable);
                if (!loopVarSymbol && symbols.RootScope()) {
                    loopVarSymbol = symbols.RootScope()->LookupLocal(forStmt->var, SymbolKind::Variable);
                }
                if (loopVarSymbol && loopVarSymbol->type) {
                    loopVarExpr.type = loopVarSymbol->type;
                } else if (forStmt->varType) {
                    loopVarExpr.type = forStmt->varType;
                } else {
                    loopVarExpr.type = TypeRefFromSuffix(forStmt->var);
                    if (!loopVarExpr.type) {
                        loopVarExpr.type = BuiltinType::Single();
                    }
                }
                loopVar = GenVariable(loopVarExpr);
            }

            const std::string startExpr = forStmt->start ? GenExpr(*forStmt->start) : std::string("0");
            const std::string stepExpr = (forStmt->step.has_value() && forStmt->step.value()) ? GenExpr(*forStmt->step.value()) : std::string("1");

            // Find the pre-emitted temps by index (FOR loops visited in same order during collect + gen)
            int32_t localForIdx = forLoopGenIndex++;
            std::string stepVar, limitVar;
            if (localForIdx < static_cast<int32_t>(functionForLoopTemporaries.size())) {
                stepVar = functionForLoopTemporaries[localForIdx].stepVar;
                limitVar = functionForLoopTemporaries[localForIdx].limitVar;
            } else {
                // Fallback: emit temps inline (shouldn't happen with correct two-pass)
                const std::string suffix = std::to_string(++tempCounter);
                stepVar = "__for_step_" + suffix;
                limitVar = "__for_limit_" + suffix;
            }

            // Scope opened after label keeps temporaries re-enterable via indirect goto
            EmitLine("{");
            // Re-init temporaries each loop iteration (for error retry semantics)
            EmitLine(stepVar + " = " + stepExpr + ";");
            EmitLine(limitVar + " = " + GenExpr(*forStmt->limit) + ";");
            EmitLine("for (" + loopVar + " = " + startExpr + "; ((" + stepVar + " >= 0) ? (" + loopVar + " <= " + limitVar + ") : (" + loopVar +
                     " >= " + limitVar + ")); " + loopVar + " = static_cast<decltype(" + loopVar + ")>(" + loopVar + " + " + stepVar + ")) {");
            {
                ++loopDepth;
                if (forStmt->body) {
                    if (auto *block = dynamic_cast<const BlockStmt *>(forStmt->body.get())) {
                        GenBlock(*block);
                    } else {
                        GenStmt(*forStmt->body);
                    }
                }
                --loopDepth;
            }
            EmitLine("}"); // for body close
            EmitLine("}"); // scope close
        } else {
            if (auto *block = dynamic_cast<const BlockStmt *>(&stmt)) {
                GenBlock(*block);
            } else if (auto *dim = dynamic_cast<const DimStmt *>(&stmt)) {
                GenDim(*dim);
            } else if (dynamic_cast<const MetaStmt *>(&stmt)) {
                // Parsed metadata-style statements (for example _DEFINE) are no-ops.
            } else if (dynamic_cast<const OptionBaseStmt *>(&stmt)) {
                // OPTION BASE is compile-time only; semantic analysis consumes it.
            } else if (auto *defType = dynamic_cast<const DefTypeStmt *>(&stmt)) {
                (void)defType; // compile-time only
            } else if (dynamic_cast<const EnumDefStmt *>(&stmt)) {
                // _ENUM is compile-time only; emitted in emitTypes.
            } else if (auto *defSeg = dynamic_cast<const DefSegStmt *>(&stmt)) {
                if (defSeg->segment) {
                    EmitLine("static_cast<void>(" + GenExpr(*defSeg->segment) + ");");
                }
                EmitLine("QBX::Error::Raise(QBX::Error::Code::FeatureRemoved);");
            } else if (auto *cst = dynamic_cast<const ConstStmt *>(&stmt)) {
                GenConst(*cst);
            } else if (auto *draw = dynamic_cast<const DrawStmt *>(&stmt)) {
                GenDraw(*draw);

            } else if (auto *lock = dynamic_cast<const LockStmt *>(&stmt)) {
                GenLock(*lock);
            } else if (auto *key = dynamic_cast<const KeyStmt *>(&stmt)) {
                GenKey(*key);
            } else if (auto *onEvent = dynamic_cast<const OnEventStmt *>(&stmt)) {
                GenOnEvent(*onEvent);
            } else if (auto *print = dynamic_cast<const PrintStmt *>(&stmt)) {
                GenPrint(*print);
            } else if (auto *open = dynamic_cast<const OpenStmt *>(&stmt)) {
                GenOpen(*open);
            } else if (auto *close = dynamic_cast<const CloseStmt *>(&stmt)) {
                GenClose(*close);
            } else if (auto *outStmt = dynamic_cast<const OutStmt *>(&stmt)) {
                GenOut(*outStmt);
            } else if (auto *runStmt = dynamic_cast<const RunStmt *>(&stmt)) {
                GenRun(*runStmt);
            } else if (auto *chainStmt = dynamic_cast<const ChainStmt *>(&stmt)) {
                GenChain(*chainStmt);
            } else if (auto *input = dynamic_cast<const InputStmt *>(&stmt)) {
                GenInput(*input);
            } else if (auto *assign = dynamic_cast<const AssignStmt *>(&stmt)) {
                GenAssign(*assign);
            } else if (auto *ifStmt = dynamic_cast<const IfStmt *>(&stmt)) {
                GenIf(*ifStmt);
            } else if (auto *selectStmt = dynamic_cast<const SelectStmt *>(&stmt)) {
                GenSelect(*selectStmt);
            } else if (auto *doLoopStmt = dynamic_cast<const DoLoopStmt *>(&stmt)) {
                GenDoLoop(*doLoopStmt);
            } else if (auto *whileStmt = dynamic_cast<const WhileStmt *>(&stmt)) {
                GenWhile(*whileStmt);
            } else if (auto *lineStmt = dynamic_cast<const LineStmt *>(&stmt)) {
                GenLine(*lineStmt);
            } else if (auto *circleStmt = dynamic_cast<const CircleStmt *>(&stmt)) {
                GenCircle(*circleStmt);
            } else if (auto *paintStmt = dynamic_cast<const PaintStmt *>(&stmt)) {
                GenPaint(*paintStmt);
            } else if (auto *paletteStmt = dynamic_cast<const PaletteStmt *>(&stmt)) {
                GenPalette(*paletteStmt);
            } else if (auto *psetStmt = dynamic_cast<const PsetStmt *>(&stmt)) {
                GenPset(*psetStmt);
            } else if (auto *windowStmt = dynamic_cast<const WindowStmt *>(&stmt)) {
                GenWindow(*windowStmt);
            } else if (auto *viewStmt = dynamic_cast<const ViewStmt *>(&stmt)) {
                GenView(*viewStmt);
            } else if (auto *viewPrintStmt = dynamic_cast<const ViewPrintStmt *>(&stmt)) {
                GenViewPrint(*viewPrintStmt);
            } else if (auto *mapTriangleStmt = dynamic_cast<const MapTriangleStmt *>(&stmt)) {
                GenMapTriangle(*mapTriangleStmt);
            } else if (auto *depthBufferStmt = dynamic_cast<const DepthBufferStmt *>(&stmt)) {
                GenDepthBuffer(*depthBufferStmt);
            } else if (auto *putImageStmt = dynamic_cast<const PutImageStmt *>(&stmt)) {
                GenPutImage(*putImageStmt);
            } else if (auto *getPut = dynamic_cast<const GetPutStmt *>(&stmt)) {
                GenGetPut(*getPut);
            } else if (auto *call = dynamic_cast<const CallStmt *>(&stmt)) {
                GenCallStmt(*call);
            } else if (auto *eraseStmt = dynamic_cast<const EraseStmt *>(&stmt)) {
                GenErase(*eraseStmt);
            } else if (auto *label = dynamic_cast<const LabelStmt *>(&stmt)) {
                GenLabel(*label);
            } else if (auto *gt = dynamic_cast<const GotoStmt *>(&stmt)) {
                GenGoto(*gt);
            } else if (auto *gs = dynamic_cast<const GosubStmt *>(&stmt)) {
                GenGosub(*gs);
            } else if (auto *ret = dynamic_cast<const ReturnStmt *>(&stmt)) {
                GenReturn(*ret);
            } else if (auto *ogt = dynamic_cast<const OnGotoStmt *>(&stmt)) {
                GenOnGoto(*ogt);
            } else if (auto *timer = dynamic_cast<const TimerStmt *>(&stmt)) {
                GenTimer(*timer);
            } else if (auto *sig = dynamic_cast<const SignalStmt *>(&stmt)) {
                GenSignal(*sig);
            } else if (auto *rsig = dynamic_cast<const RaiseSignalStmt *>(&stmt)) {
                GenRaiseSignal(*rsig);
            } else if (auto *uevent = dynamic_cast<const UEventStmt *>(&stmt)) {
                GenUEvent(*uevent);
            } else if (auto *suevent = dynamic_cast<const SetUEventStmt *>(&stmt)) {
                GenSetUEvent(*suevent);
            } else if (auto *oe = dynamic_cast<const OnErrorStmt *>(&stmt)) {
                GenOnError(*oe);
            } else if (auto *res = dynamic_cast<const ResumeStmt *>(&stmt)) {
                GenResume(*res);
            } else if (auto *err = dynamic_cast<const ErrorStmt *>(&stmt)) {
                GenError(*err);
            } else if (auto *assertStmt = dynamic_cast<const AssertStmt *>(&stmt)) {
                GenAssert(*assertStmt);
            } else if (auto *sub = dynamic_cast<const SubDefStmt *>(&stmt)) {
                GenSubDef(*sub);
            } else if (auto *func = dynamic_cast<const FunctionDefStmt *>(&stmt)) {
                GenFunctionDef(*func);
            } else if (auto *endStmt = dynamic_cast<const EndStmt *>(&stmt)) {
                GenEnd(*endStmt);
            } else if (auto *sysStmt = dynamic_cast<const SystemStmt *>(&stmt)) {
                GenSystem(*sysStmt);
            } else if (auto *cont = dynamic_cast<const ContinueStmt *>(&stmt)) {
                GenContinue(*cont);
            } else if (auto *ex = dynamic_cast<const ExitStmt *>(&stmt)) {
                GenExit(*ex);
            } else if (auto *read = dynamic_cast<const ReadStmt *>(&stmt)) {
                GenRead(*read);
            } else if (auto *restore = dynamic_cast<const RestoreStmt *>(&stmt)) {
                GenRestore(*restore);
            } else if (auto *sharedStmt = dynamic_cast<const SharedStmt *>(&stmt)) {
                for (const auto &decl : sharedStmt->vars) {
                    SymbolKind declKind = decl.dimensions.empty() ? SymbolKind::Variable : SymbolKind::Array;
                    Symbol *rootSym = symbols.RootScope() ? symbols.RootScope()->LookupLocal(decl.name, declKind) : nullptr;
                    if (!rootSym && symbols.RootScope()) {
                        rootSym = symbols.RootScope()->LookupLocal(decl.name);
                    }
                    if (rootSym) {
                        Symbol alias = *rootSym;
                        alias.isShared = true;
                        symbols.Declare(std::move(alias));
                    }
                }
            } else if (auto *commonStmt = dynamic_cast<const CommonStmt *>(&stmt)) {
                (void)commonStmt; // compile-time declaration only
            } else if (auto *swapStmt = dynamic_cast<const SwapStmt *>(&stmt)) {
                GenSwap(*swapStmt);
            } else if (auto *field = dynamic_cast<const FieldStmt *>(&stmt)) {
                GenField(*field);
            } else if (auto *lset = dynamic_cast<const LSetStmt *>(&stmt)) {
                GenLSet(*lset);
            } else if (auto *midStmt = dynamic_cast<const MidStmt *>(&stmt)) {
                GenMid(*midStmt);
            } else if (auto *ascStmt = dynamic_cast<const AscStmt *>(&stmt)) {
                GenAsc(*ascStmt);
            }
        }

        const bool isRunRestart = dynamic_cast<const RunStmt *>(&stmt) && !dynamic_cast<const RunStmt *>(&stmt)->filespec;
        if (!InEventHandlerThunk() && !inErrorHandlerThunk && stmtId != 0 && checkingEnabled && !isRunRestart && !dynamic_cast<const OnErrorStmt *>(&stmt) &&
            !dynamic_cast<const ResumeStmt *>(&stmt) && !dynamic_cast<const ForStmt *>(&stmt) && !dynamic_cast<const ContinueStmt *>(&stmt) &&
            !dynamic_cast<const ReturnStmt *>(&stmt)) {
            std::string includedFile = stmt.location.file.empty() ? sourcePath : stmt.location.file;
            int32_t sourceLine = stmt.location.line > 0 ? stmt.location.line : 0;
            EmitLine("QBC_ERROR_CHECK(" + std::to_string(stmtId) + ", " + std::to_string(sourceLine) + ", \"" + EscapeCppStringLiteral(includedFile) +
                     "\", \"" + EscapeCppStringLiteral(sourcePath) + "\");");
        }
    }

    inline void CodeGenerator::GenBlock(const BlockStmt &block) {
        for (const StmtPtr &stmt : block.body) {
            if (stmt) {
                GenStmt(*stmt);
            }
        }
    }

    inline void CodeGenerator::GenAssign(const AssignStmt &assign) {
        if (auto *var = dynamic_cast<const VariableExpr *>(assign.lvalue.get())) {
            if (var->builtinId == BuiltinId::Clipboard) {
                std::string rvalue = GenExpr(*assign.rvalue);
                EmitLine("QBX::System::SetClipboard(" + rvalue + ");");
                return;
            }
            if (var->builtinId == BuiltinId::ClipboardImage) {
                std::string rvalue = GenExpr(*assign.rvalue);
                EmitLine("QBX::System::SetClipboardImage(" + rvalue + ");");
                return;
            }
        }

        std::string lvalue = GenExpr(*assign.lvalue);
        std::string rvalue;
        if (auto *initList = dynamic_cast<const InitializerListExpr *>(assign.rvalue.get()); initList && assign.lvalue->type) {
            rvalue = assign.lvalue->type->CppTypeName() + GenTypedInitializerList(*initList, assign.lvalue->type.get());
        } else {
            rvalue = GenExpr(*assign.rvalue);
        }
        EmitLine(lvalue + " = " + rvalue + ";");
    }

    inline void CodeGenerator::GenDim(const DimStmt &dim) {
        for (const DimDecl &decl : dim.decls) {
            // The resolved type that carries the intended/default bounds for this declaration.
            // It is set for both member-array REDIM and ordinary DIM/REDIM.
            const TypeRef *effectiveType = nullptr;

            // Compute per-dimension lower-bound and size expressions.
            // These use the effective type for defaults when a bound is omitted.
            auto dimLbExpr = [&](std::size_t d) -> std::string {
                if (d >= decl.dimensions.size()) {
                    return "0LL";
                }
                const DimDecl::DimSpec &spec = decl.dimensions[d];
                if (spec.unspecified) {
                    if (effectiveType && d < effectiveType->dimensions.size()) {
                        return std::to_string(effectiveType->dimensions[d].lower) + "LL";
                    }
                    if (decl.resolvedType && d < decl.resolvedType->dimensions.size()) {
                        return std::to_string(decl.resolvedType->dimensions[d].lower) + "LL";
                    }
                    return "0LL";
                }
                if (spec.lower.has_value() && spec.lower.value()) {
                    return "static_cast<int64_t>(" + GenExpr(*spec.lower.value()) + ")";
                }
                // No explicit lower: use the semantic-resolved lower bound from the type.
                // This captures OPTION BASE 1 and other compiler-applied defaults.
                if (effectiveType && d < effectiveType->dimensions.size()) {
                    return std::to_string(effectiveType->dimensions[d].lower) + "LL";
                }
                if (decl.resolvedType && d < decl.resolvedType->dimensions.size()) {
                    return std::to_string(decl.resolvedType->dimensions[d].lower) + "LL";
                }
                return "0LL";
            };
            auto dimSzExpr = [&](std::size_t d) -> std::string {
                if (d >= decl.dimensions.size()) {
                    return "0LL";
                }
                const DimDecl::DimSpec &spec = decl.dimensions[d];
                if (spec.unspecified) {
                    return "0LL";
                }
                std::string lb = dimLbExpr(d);
                std::string ub = spec.upper ? ("static_cast<int64_t>(" + GenExpr(*spec.upper) + ")") : "0LL";
                return "QBX::ArrayDimensionSize(" + lb + ", " + ub + ")";
            };
            auto buildBoundsArgs = [&](std::size_t ndim) -> std::pair<std::string, std::string> {
                std::string lbArgs = "{";
                std::string szArgs = "{";
                for (std::size_t d = 0; d < ndim; ++d) {
                    if (d > 0) {
                        lbArgs += ", ";
                        szArgs += ", ";
                    }
                    lbArgs += dimLbExpr(d);
                    szArgs += dimSzExpr(d);
                }
                lbArgs += "}";
                szArgs += "}";
                return {lbArgs, szArgs};
            };

            // Member-array REDIM (e.g. `REDIM item(0).Values(0 To 3)`).
            if (decl.memberObject) {
                std::string objExpr = GenExpr(*decl.memberObject);
                const TypeRef *memberType = &decl.type;
                std::string resolvedMember = decl.name;
                if (decl.memberObject->type) {
                    const TypeRef *parentType = decl.memberObject->type.get();
                    if (parentType->IsArray() && parentType->elementType) {
                        parentType = parentType->elementType.get();
                    }
                    if (parentType->IsUserType()) {
                        const UserTypeInfo *udti = types.FindUserType(parentType->userTypeName);
                        if (udti) {
                            if (const UserTypeField *fld = udti->FindField(decl.name)) {
                                memberType = fld->type.get();
                                resolvedMember = fld->name;
                            }
                        }
                    }
                }
                effectiveType = memberType;

                if (effectiveType && !effectiveType->IsFixedArray() && effectiveType->IsArray() && effectiveType->elementType) {
                    TypeRef elementType = *effectiveType->elementType;
                    const std::size_t ndim = decl.dimensions.size();
                    auto [lbArgs, szArgs] = buildBoundsArgs(ndim);
                    std::string init = DefaultValueExpr(elementType);
                    if (dim.isRedim && dim.isPreserve) {
                        EmitLine(objExpr + "." + MangleField(resolvedMember) + ".PreserveResize(" + lbArgs + ", " + szArgs + ", " + init + ", " +
                                 (dim.isRetain ? std::string("true") : "false") + ");");
                    } else {
                        EmitLine(objExpr + "." + MangleField(resolvedMember) + ".Resize(" + lbArgs + ", " + szArgs + ", " + init + ");");
                    }
                } else {
                    // Fixed-size member array: zero-fill on non-preserve REDIM.
                    if (!dim.isPreserve) {
                        EmitLine(objExpr + "." + MangleField(resolvedMember) + " = " + (effectiveType ? effectiveType->CppTypeName() : "int32_t") + "{};");
                    }
                }
                continue;
            }

            SymbolKind declKind = decl.dimensions.empty() ? SymbolKind::Variable : SymbolKind::Array;
            Symbol *declSymbol = symbols.Lookup(decl.name, declKind);
            if (!declSymbol && symbols.RootScope()) {
                declSymbol = symbols.RootScope()->LookupLocal(decl.name, declKind);
            }

            TypeRef declaredType = decl.type.kind == TypeRef::Kind::Unknown ? *BuiltinType::Single() : decl.type;
            TypeRef storageType = (declSymbol && declSymbol->type) ? *declSymbol->type : (decl.resolvedType ? *decl.resolvedType : declaredType);
            effectiveType = &storageType;
            TypeRef elementType = (effectiveType->IsArray() && effectiveType->elementType) ? *effectiveType->elementType : declaredType;
            std::string tempName = MangleVar(decl.name, storageType);
            if (declSymbol && !declSymbol->commonBlock.empty()) {
                tempName = "COMMON_" + QBX::String::ToUpperIdentifier(declSymbol->commonBlock) + "::" + tempName;
            }
            auto localIt =
                std::find_if(functionLocalVariables.begin(), functionLocalVariables.end(), [&](const LocalVarInfo &info) { return info.name == tempName; });
            bool isCollectedLocalVar = localIt != functionLocalVariables.end();
            bool isGlobalVar = (declSymbol && declSymbol->isShared) ||
                               (declSymbol && symbols.RootScope() && symbols.RootScope()->LookupLocal(CanonicalSymbolName(decl.name), declKind) == declSymbol);

            if (!isCollectedLocalVar && !isGlobalVar) {
                if (decl.dimensions.empty()) {
                    EmitLine(elementType.CppTypeName() + " " + tempName + "{};");
                } else if (storageType.IsFixedArray()) {
                    EmitLine(storageType.CppTypeName() + " " + tempName + "{};");
                } else {
                    // Dynamic array: QBX::DArray owns the data and per-dimension bounds.
                    EmitLine(storageType.CppTypeName() + " " + tempName + ";");
                }
            }

            if (decl.initializer.has_value() && decl.initializer.value()) {
                std::string exprStr;
                if (auto *initList = dynamic_cast<const InitializerListExpr *>(decl.initializer.value().get())) {
                    exprStr = storageType.CppTypeName() + GenTypedInitializerList(*initList, &storageType);
                } else {
                    exprStr = GenExpr(*decl.initializer.value());
                }
                EmitLine(tempName + " = " + exprStr + ";");
            } else if (!decl.dimensions.empty() && !storageType.IsFixedArray()) {
                const std::size_t ndim = decl.dimensions.size();
                auto [lbArgs, szArgs] = buildBoundsArgs(ndim);
                std::string init = DefaultValueExpr(elementType);
                if (dim.isRedim && dim.isPreserve) {
                    EmitLine(tempName + ".PreserveResize(" + lbArgs + ", " + szArgs + ", " + init + ", " + (dim.isRetain ? std::string("true") : "false") +
                             ");");
                } else {
                    EmitLine(tempName + ".Resize(" + lbArgs + ", " + szArgs + ", " + init + ");");
                }
            }
        }

        for (const auto &stmt : dim.inlineAssignments) {
            GenStmt(*stmt);
        }
    }

    inline void CodeGenerator::GenConst(const ConstStmt &cst) {
        if (!cst.value || constInlineScopes.empty()) {
            return;
        }

        std::string value;
        Symbol *symbol = symbols.Lookup(cst.name, SymbolKind::Constant);
        if (!symbol && symbols.RootScope()) {
            symbol = symbols.RootScope()->LookupLocal(cst.name, SymbolKind::Constant);
        }

        if (symbol) {
            const TypeRef &type = symbol->type ? *symbol->type : *BuiltinType::Single();
            if (symbol->constIsStr || type.IsString()) {
                value = "QBX::DString(\"" + EscapeCppStringLiteral(symbol->constStr) + "\")";
            } else if (symbol->constIsFloat || type.kind == TypeRef::Kind::Single || type.kind == TypeRef::Kind::Double || type.kind == TypeRef::Kind::Float) {
                value = "static_cast<" + type.CppTypeName() + ">(" + FormatCppFloatLiteral(symbol->constFloat, type.kind) + ")";
            } else if (type.IsUnsigned()) {
                std::ostringstream ss;
                ss << "static_cast<" << type.CppTypeName() << ">(0x" << std::hex << std::uppercase << static_cast<uint64_t>(symbol->constInt) << "ULL)";
                value = ss.str();
            } else if (symbol->constInt == std::numeric_limits<int64_t>::min()) {
                value = "static_cast<" + type.CppTypeName() + ">(0x8000000000000000ULL)";
            } else {
                value = "static_cast<" + type.CppTypeName() + ">(" + std::to_string(symbol->constInt) + "LL)";
            }
        } else {
            TypeRef type = cst.value->type ? *cst.value->type : *BuiltinType::Single();
            if (cst.declaredType.has_value()) {
                type = cst.declaredType.value();
            }

            std::string expr = GenExpr(*cst.value);
            if (type.IsString()) {
                value = expr;
            } else {
                value = "static_cast<" + type.CppTypeName() + ">(" + expr + ")";
            }
        }

        constInlineScopes.back()[CanonicalConstName(cst.name)] = value;
    }

    inline void CodeGenerator::GenIf(const IfStmt &ifStmt) {
        if (ifStmt.branches.empty()) {
            return;
        }

        bool emittedAnyConditional = false;
        for (const IfBranch &branch : ifStmt.branches) {
            if (branch.condition) {
                const std::string keyword = emittedAnyConditional ? "else if" : "if";
                EmitLine(keyword + " (" + GenExpr(*branch.condition) + ") {");
                {
                    if (branch.body) {
                        if (auto *block = dynamic_cast<const BlockStmt *>(branch.body.get())) {
                            GenBlock(*block);
                        } else {
                            GenStmt(*branch.body);
                        }
                    }
                }
                EmitLine("}");
                emittedAnyConditional = true;
            } else {
                EmitLine("else {");
                {
                    if (branch.body) {
                        if (auto *block = dynamic_cast<const BlockStmt *>(branch.body.get())) {
                            GenBlock(*block);
                        } else {
                            GenStmt(*branch.body);
                        }
                    }
                }
                EmitLine("}");
            }
        }
    }

    inline void CodeGenerator::GenSelect(const SelectStmt &sel) {
        int32_t currentSelectIdx = currentProcSelectGenIndex++;
        std::string testVar, matchedVar;
        if (currentSelectIdx < static_cast<int32_t>(functionSelectCaseTemporaries.size())) {
            testVar = functionSelectCaseTemporaries[currentSelectIdx].testVar;
            matchedVar = functionSelectCaseTemporaries[currentSelectIdx].matchedVar;
        } else {
            const std::string suffix = std::to_string(++tempCounter);
            testVar = "__select_value_" + suffix;
            matchedVar = "__select_matched_" + suffix;
        }

        const std::string selectEndLabel = "__qbc_select_end_" + std::to_string(++tempCounter);
        selectLabelStack.push_back(SelectLabelContext{selectEndLabel, selectEndLabel});

        EmitLine("{");
        {
            if (currentSelectIdx >= static_cast<int32_t>(functionSelectCaseTemporaries.size())) {
                EmitLine("const auto " + testVar + " = " + GenExpr(*sel.testExpr) + ";");
                EmitLine("bool " + matchedVar + " = false;");
            } else {
                EmitLine(testVar + " = " + GenExpr(*sel.testExpr) + ";");
                EmitLine(matchedVar + " = false;");
            }

            auto opText = [](TokenKind op) -> const char * {
                switch (op) {
                case TokenKind::Eq:
                    return "==";
                case TokenKind::NotEq:
                    return "!=";
                case TokenKind::Lt:
                    return "<";
                case TokenKind::LtEq:
                    return "<=";
                case TokenKind::Gt:
                    return ">";
                case TokenKind::GtEq:
                    return ">=";
                default:
                    return "==";
                }
            };

            for (const CaseClause &clause : sel.cases) {
                const std::string nextCaseLabel = sel.everyCase ? ("__qbc_case_next_" + std::to_string(++tempCounter)) : selectEndLabel;
                selectLabelStack.back().nextCaseLabel = nextCaseLabel;

                std::string cond;
                if (clause.ranges.empty()) {
                    cond = "!" + matchedVar;
                } else {
                    for (size_t i = 0; i < clause.ranges.size(); ++i) {
                        const CaseClause::Range &range = clause.ranges[i];
                        std::string rangeCond;
                        if (range.isIs) {
                            rangeCond = "(" + testVar + " " + std::string(opText(range.isOp)) + " " + GenExpr(*range.low) + ")";
                        } else if (range.high.has_value() && range.high.value()) {
                            rangeCond = "((" + testVar + " >= " + GenExpr(*range.low) + ") && (" + testVar + " <= " + GenExpr(*range.high.value()) + "))";
                        } else {
                            rangeCond = "(" + testVar + " == " + GenExpr(*range.low) + ")";
                        }

                        if (i == 0) {
                            cond = rangeCond;
                        } else {
                            cond += " || " + rangeCond;
                        }
                    }
                    if (!sel.everyCase) {
                        cond = "(!" + matchedVar + " && (" + cond + "))";
                    }
                }

                EmitLine("if (" + cond + ") {");
                {
                    EmitLine(matchedVar + " = true;");
                    if (clause.body) {
                        if (auto *block = dynamic_cast<const BlockStmt *>(clause.body.get())) {
                            GenBlock(*block);
                        } else {
                            GenStmt(*clause.body);
                        }
                    }
                }
                EmitLine("}");
                if (sel.everyCase) {
                    EmitLine(nextCaseLabel + ": ;");
                }
            }
        }
        EmitLine("}");
        EmitLine(selectEndLabel + ": ;");
        selectLabelStack.pop_back();
    }

    inline void CodeGenerator::GenDoLoop(const DoLoopStmt &doLoop) {
        if (doLoop.postCondition.has_value() && doLoop.postCondition.value()) {
            const std::string cond = GenExpr(*doLoop.postCondition.value());
            const std::string postExpr = doLoop.postIsWhile ? cond : "!(" + cond + ")";
            EmitLine("do {");
            {
                if (doLoop.preCondition.has_value() && doLoop.preCondition.value()) {
                    const std::string preCond = GenExpr(*doLoop.preCondition.value());
                    if (doLoop.preIsWhile) {
                        EmitLine("if (!(" + preCond + ")) break;");
                    } else {
                        EmitLine("if (" + preCond + ") break;");
                    }
                }
                ++loopDepth;
                if (doLoop.body) {
                    if (auto *block = dynamic_cast<const BlockStmt *>(doLoop.body.get())) {
                        GenBlock(*block);
                    } else {
                        GenStmt(*doLoop.body);
                    }
                }
                --loopDepth;
            }
            EmitLine("} while (" + postExpr + ");");
        } else if (doLoop.preCondition.has_value() && doLoop.preCondition.value()) {
            const std::string cond = GenExpr(*doLoop.preCondition.value());
            const std::string preExpr = doLoop.preIsWhile ? cond : "!(" + cond + ")";
            EmitLine("while (" + preExpr + ") {");
            {
                ++loopDepth;
                if (doLoop.body) {
                    if (auto *block = dynamic_cast<const BlockStmt *>(doLoop.body.get())) {
                        GenBlock(*block);
                    } else {
                        GenStmt(*doLoop.body);
                    }
                }
                --loopDepth;
            }
            EmitLine("}");
        } else {
            EmitLine("while (true) {");
            {
                ++loopDepth;
                if (doLoop.body) {
                    if (auto *block = dynamic_cast<const BlockStmt *>(doLoop.body.get())) {
                        GenBlock(*block);
                    } else {
                        GenStmt(*doLoop.body);
                    }
                }
                --loopDepth;
            }
            EmitLine("}");
        }
    }

    inline void CodeGenerator::GenWhile(const WhileStmt &whl) {
        const std::string cond = whl.condition ? GenExpr(*whl.condition) : std::string("false");
        EmitLine("while (" + cond + ") {");
        {
            ++loopDepth;
            if (whl.body) {
                if (auto *block = dynamic_cast<const BlockStmt *>(whl.body.get())) {
                    GenBlock(*block);
                } else {
                    GenStmt(*whl.body);
                }
            }
            --loopDepth;
        }
        EmitLine("}");
    }

    inline void CodeGenerator::GenSubDef(const SubDefStmt &sub) {
        std::string subName = MangleSub(sub.name);
        if (QBX::String::ToUpper(sub.name) == Keyword::K__GL) {
            hasGlSub = true;
        }

        std::ostringstream signature;
        for (size_t i = 0; i < sub.params.size(); ++i) {
            const ParamDecl &param = sub.params[i];
            TypeRef paramType = param.type.kind == TypeRef::Kind::Unknown ? TypeRefValueFromSuffix(param.name) : param.type;
            if (i) {
                signature << ", ";
            }
            signature << EmitParamType(paramType, param.isArray, param.byVal, param.isConst);
            signature << MangleVar(param.name, paramType);
        }

        EmitLine("void " + subName + "(" + signature.str() + ") {");
        stmtIdCounter = 0;
        localErrGuardEmittedInProc = false;
        EmitLine("QBC_RESUME_VARS();");
        if (ProcBodyHasLocalError(sub.body.get())) {
            EmitLine("QBX::LocalErrorScope __qbc_local_err_guard_" + std::to_string(++localErrGuardCounter) + "{};");
            localErrGuardEmittedInProc = true;
        }

        // Two-pass: collect all FOR-loop temporaries, local variables, and select-case temps first, emit at function scope before any labels
        // This avoids clang's indirect-goto static analysis complaining about jumps past init.
        functionForLoopTemporaries.clear();
        currentProcForTempCount = 0;
        forLoopGenIndex = 0;
        currentProcIsStatic = sub.isStatic;
        functionLocalVariables.clear();
        functionSelectCaseTemporaries.clear();
        currentProcSelectGenIndex = 0;
        currentProcLabels.clear();
        if (sub.body)
            CollectLabels(*sub.body);
        currentProcParamNames.clear();
        // Add function parameters to collected variables so GenVariable can find them
        for (const ParamDecl &param : sub.params) {
            TypeRef paramType = param.type.kind == TypeRef::Kind::Unknown ? TypeRefValueFromSuffix(param.name) : param.type;
            std::string mangled = MangleVar(param.name, paramType);
            currentProcParamNames.insert(CanonicalSymbolName(param.name));
            if (std::none_of(functionLocalVariables.begin(), functionLocalVariables.end(), [&](const LocalVarInfo &info) { return info.name == mangled; })) {
                LocalVarInfo info;
                info.name = mangled;
                info.baseName = CanonicalSymbolName(param.name);
                info.type = paramType.CppTypeName();
                info.typeRef = types.Intern(paramType);
                info.isParam = true;
                info.isFixedArray = paramType.IsFixedArray();
                functionLocalVariables.push_back(info);
            }
        }
        if (sub.body) {
            CollectForLoopTemperies(*sub.body);
            CollectLocalVariables(*sub.body);
            CollectSelectCaseTemps(*sub.body);
        }
        EmitForLoopTempPrologue();
        EmitLocalVariablePrologue();
        EmitSelectCaseTempPrologue();
        EmitLine("while (true) {");
        EmitLine("try {");
        EmitLine("if (__qbc_resume_stmt != 0) goto __qbc_resume_dispatch;");

        symbols.PushScope(sub.name);
        for (const ParamDecl &param : sub.params) {
            TypeRef paramType = param.type.kind == TypeRef::Kind::Unknown ? TypeRefValueFromSuffix(param.name) : param.type;
            std::shared_ptr<TypeRef> pType = types.Intern(paramType);
            Symbol paramSym(pType->IsArray() ? SymbolKind::Array : SymbolKind::Variable, param.name, pType, sub.location);
            paramSym.isDynamic = pType->dynamicArray;
            paramSym.isStatic = !pType->dynamicArray;
            paramSym.isConst = param.isConst;
            symbols.Declare(std::move(paramSym));
        }
        subStack.push_back(&sub);
        constInlineScopes.push_back(constInlineScopes.back());
        if (sub.body) {
            if (auto *block = dynamic_cast<const BlockStmt *>(sub.body.get())) {
                GenBlock(*block);
            } else {
                GenStmt(*sub.body);
            }
        }
        EmitLine("QBC_STMT_LABEL(" + std::to_string(stmtIdCounter + 1) + ");");
        EmitLine("return;");
        EmitResumeDispatch(stmtIdCounter + 1);
        constInlineScopes.pop_back();
        subStack.pop_back();
        symbols.PopScope();
        currentProcIsStatic = false;
        EmitLine("}");
    }

    inline void CodeGenerator::GenFunctionDef(const FunctionDefStmt &func) {
        std::string funcName = MangleFunction(func.name, func.returnType);
        std::string returnType = func.returnType.CppTypeName();

        std::ostringstream signature;
        for (size_t i = 0; i < func.params.size(); ++i) {
            const ParamDecl &param = func.params[i];
            TypeRef paramType = param.type.kind == TypeRef::Kind::Unknown ? TypeRefValueFromSuffix(param.name) : param.type;
            if (i) {
                signature << ", ";
            }
            signature << EmitParamType(paramType, param.isArray, param.byVal, param.isConst);
            signature << MangleVar(param.name, paramType);
        }

        std::string resultVar = MangleVar(func.name, func.returnType);
        std::string baseName(StripTypeSuffix(func.name));
        std::string baseResultVar;
        if (!baseName.empty()) {
            baseResultVar = MangleVar(baseName, func.returnType);
        }

        // Disable UBSan indirect-goto static analysis for generated functions
        // Our error recovery uses indirect goto which triggers false positives
        // when labels are inside nested control flow blocks

        EmitLine(returnType + (func.returnByRef ? " &" : " ") + funcName + "(" + signature.str() + ") {");
        stmtIdCounter = 0;
        localErrGuardEmittedInProc = false;
        EmitLine("QBC_RESUME_VARS();");
        if (ProcBodyHasLocalError(func.body.get())) {
            EmitLine("QBX::LocalErrorScope __qbc_local_err_guard_" + std::to_string(++localErrGuardCounter) + "{};");
            localErrGuardEmittedInProc = true;
        }

        // Two-pass: collect all FOR-loop temporaries, local variables, and select-case temps first, emit at function scope before any labels
        functionForLoopTemporaries.clear();
        currentProcForTempCount = 0;
        forLoopGenIndex = 0;
        currentProcIsStatic = func.isStatic;
        functionLocalVariables.clear();
        functionSelectCaseTemporaries.clear();
        currentProcSelectGenIndex = 0;
        currentProcLabels.clear();
        if (func.body)
            CollectLabels(*func.body);
        currentProcParamNames.clear();
        // Add function parameters to collected variables so GenVariable can find them
        for (const ParamDecl &param : func.params) {
            TypeRef paramType = param.type.kind == TypeRef::Kind::Unknown ? TypeRefValueFromSuffix(param.name) : param.type;
            std::string mangled = MangleVar(param.name, paramType);
            currentProcParamNames.insert(CanonicalSymbolName(param.name));
            if (std::none_of(functionLocalVariables.begin(), functionLocalVariables.end(), [&](const LocalVarInfo &info) { return info.name == mangled; })) {
                LocalVarInfo info;
                info.name = mangled;
                info.baseName = CanonicalSymbolName(param.name);
                info.type = paramType.CppTypeName();
                info.typeRef = types.Intern(paramType);
                info.isParam = true;
                info.isFixedArray = paramType.IsFixedArray();
                functionLocalVariables.push_back(info);
            }
        }
        if (func.body) {
            CollectForLoopTemperies(*func.body);
            CollectLocalVariables(*func.body);
            CollectSelectCaseTemps(*func.body);
        }
        EmitForLoopTempPrologue();
        EmitLocalVariablePrologue();
        EmitSelectCaseTempPrologue();

        symbols.PushScope(func.name);
        for (const ParamDecl &param : func.params) {
            TypeRef paramType = param.type.kind == TypeRef::Kind::Unknown ? TypeRefValueFromSuffix(param.name) : param.type;
            std::shared_ptr<TypeRef> pType = types.Intern(paramType);
            Symbol paramSym(pType->IsArray() ? SymbolKind::Array : SymbolKind::Variable, param.name, pType, func.location);
            paramSym.isDynamic = pType->dynamicArray;
            paramSym.isStatic = !pType->dynamicArray;
            paramSym.isConst = param.isConst;
            symbols.Declare(std::move(paramSym));
        }
        functionStack.push_back(&func);
        constInlineScopes.push_back(constInlineScopes.back());
        if (func.returnByRef) {
            EmitLine("static " + returnType + " __byref_return_storage{};");
            EmitLine(returnType + " &" + resultVar + " = __byref_return_storage;");
        } else {
            EmitLine(returnType + " " + resultVar + "{};");
        }
        if (!baseResultVar.empty() && baseResultVar != resultVar) {
            EmitLine(returnType + " &" + baseResultVar + " = " + resultVar + ";");
        }
        EmitLine("while (true) {");
        EmitLine("try {");
        EmitLine("if (__qbc_resume_stmt != 0) goto __qbc_resume_dispatch;");
        if (func.body) {
            if (auto *block = dynamic_cast<const BlockStmt *>(func.body.get())) {
                GenBlock(*block);
            } else {
                GenStmt(*func.body);
            }
        }
        EmitLine("QBC_STMT_LABEL(" + std::to_string(stmtIdCounter + 1) + ");");
        constInlineScopes.pop_back();
        EmitLine("return " + resultVar + ";");
        EmitResumeDispatch(stmtIdCounter + 1);
        functionStack.pop_back();
        symbols.PopScope();
        currentProcIsStatic = false;
        EmitLine("}");
    }

    inline void CodeGenerator::CollectForLoopTemperies(const Stmt &stmt) {
        // Walk the AST to find all FOR loops and collect their temp info.
        // Each FOR loop gets a unique suffix for its temp variables.
        if (auto *forStmt = dynamic_cast<const ForStmt *>(&stmt)) {
            const std::string suffix = std::to_string(++currentProcForTempCount);
            ForLoopTempInfo info;
            info.stepVar = "__for_step_" + suffix;
            info.limitVar = "__for_limit_" + suffix;
            info.loopVarStmtId = stmtIdCounter; // Will be set to current stmtId after increment
            functionForLoopTemporaries.push_back(info);
            if (forStmt->body) {
                if (auto *block = dynamic_cast<const BlockStmt *>(forStmt->body.get())) {
                    for (const auto &child : block->body) {
                        if (child)
                            CollectForLoopTemperies(*child);
                    }
                } else {
                    CollectForLoopTemperies(*forStmt->body);
                }
            }
            return;
        }

        // Recurse into child statements
        if (auto *block = dynamic_cast<const BlockStmt *>(&stmt)) {
            for (const auto &child : block->body) {
                if (child)
                    CollectForLoopTemperies(*child);
            }
            return;
        }

        if (auto *ifStmt = dynamic_cast<const IfStmt *>(&stmt)) {
            // IfStmt uses branches vector (branches[0] = IF, rest = ELSEIF, last optional ELSE)
            for (const auto &branch : ifStmt->branches) {
                if (branch.body) {
                    if (auto *block = dynamic_cast<const BlockStmt *>(branch.body.get())) {
                        for (const auto &child : block->body) {
                            if (child)
                                CollectForLoopTemperies(*child);
                        }
                    } else {
                        CollectForLoopTemperies(*branch.body);
                    }
                }
            }
            return;
        }

        if (auto *sel = dynamic_cast<const SelectStmt *>(&stmt)) {
            for (const auto &caseClause : sel->cases) {
                if (caseClause.body) {
                    if (auto *block = dynamic_cast<const BlockStmt *>(caseClause.body.get())) {
                        for (const auto &child : block->body) {
                            if (child)
                                CollectForLoopTemperies(*child);
                        }
                    } else {
                        CollectForLoopTemperies(*caseClause.body);
                    }
                }
            }
            return;
        }

        if (auto *doLoop = dynamic_cast<const DoLoopStmt *>(&stmt)) {
            if (doLoop->body) {
                if (auto *block = dynamic_cast<const BlockStmt *>(doLoop->body.get())) {
                    for (const auto &child : block->body) {
                        if (child)
                            CollectForLoopTemperies(*child);
                    }
                } else {
                    CollectForLoopTemperies(*doLoop->body);
                }
            }
            return;
        }

        if (auto *whileStmt = dynamic_cast<const WhileStmt *>(&stmt)) {
            if (whileStmt->body) {
                if (auto *block = dynamic_cast<const BlockStmt *>(whileStmt->body.get())) {
                    for (const auto &child : block->body) {
                        if (child)
                            CollectForLoopTemperies(*child);
                    }
                } else {
                    CollectForLoopTemperies(*whileStmt->body);
                }
            }
            return;
        }

        // CallStmt, SubDefStmt, FunctionDefStmt and other leaf statements
        // (Dim, Assign, Print, etc.) don't contain nested statements.
    }

    inline void CodeGenerator::EmitForLoopTempPrologue() {
        // Emit all FOR-loop temporaries at function scope before any labels.
        // This avoids clang's indirect-goto static analysis complaining about
        // jumps past variable initialization.
        for (const auto &info : functionForLoopTemporaries) {
            EmitLine("auto " + info.stepVar + " = 0;");
            EmitLine("auto " + info.limitVar + " = 0;");
        }
    }

    inline void CodeGenerator::CollectSelectCaseTemps(const Stmt &stmt) {
        if (auto *sel = dynamic_cast<const SelectStmt *>(&stmt)) {
            int32_t idx = static_cast<int32_t>(functionSelectCaseTemporaries.size());
            std::string testType = "QBX::DString";
            if (sel->testExpr && sel->testExpr->type) {
                testType = sel->testExpr->type->CppTypeName();
            }
            functionSelectCaseTemporaries.push_back({"__select_value_" + std::to_string(idx), "__select_matched_" + std::to_string(idx), testType});
            for (const auto &caseClause : sel->cases) {
                if (caseClause.body) {
                    if (auto *block = dynamic_cast<const BlockStmt *>(caseClause.body.get())) {
                        for (const auto &child : block->body) {
                            if (child)
                                CollectSelectCaseTemps(*child);
                        }
                    } else {
                        CollectSelectCaseTemps(*caseClause.body);
                    }
                }
            }
            return;
        }
        if (auto *block = dynamic_cast<const BlockStmt *>(&stmt)) {
            for (const auto &child : block->body) {
                if (child)
                    CollectSelectCaseTemps(*child);
            }
        } else if (auto *ifStmt = dynamic_cast<const IfStmt *>(&stmt)) {
            for (const auto &branch : ifStmt->branches) {
                if (branch.body) {
                    if (auto *block = dynamic_cast<const BlockStmt *>(branch.body.get())) {
                        for (const auto &child : block->body) {
                            if (child)
                                CollectSelectCaseTemps(*child);
                        }
                    } else {
                        CollectSelectCaseTemps(*branch.body);
                    }
                }
            }
        } else if (auto *forStmt = dynamic_cast<const ForStmt *>(&stmt)) {
            if (forStmt->body) {
                if (auto *block = dynamic_cast<const BlockStmt *>(forStmt->body.get())) {
                    for (const auto &child : block->body) {
                        if (child)
                            CollectSelectCaseTemps(*child);
                    }
                } else {
                    CollectSelectCaseTemps(*forStmt->body);
                }
            }
        } else if (auto *doLoop = dynamic_cast<const DoLoopStmt *>(&stmt)) {
            if (doLoop->body) {
                if (auto *block = dynamic_cast<const BlockStmt *>(doLoop->body.get())) {
                    for (const auto &child : block->body) {
                        if (child)
                            CollectSelectCaseTemps(*child);
                    }
                } else {
                    CollectSelectCaseTemps(*doLoop->body);
                }
            }
        } else if (auto *whileStmt = dynamic_cast<const WhileStmt *>(&stmt)) {
            if (whileStmt->body) {
                if (auto *block = dynamic_cast<const BlockStmt *>(whileStmt->body.get())) {
                    for (const auto &child : block->body) {
                        if (child)
                            CollectSelectCaseTemps(*child);
                    }
                } else {
                    CollectSelectCaseTemps(*whileStmt->body);
                }
            }
        }
    }

    inline void CodeGenerator::EmitSelectCaseTempPrologue() {
        for (const auto &info : functionSelectCaseTemporaries) {
            EmitLine(info.testType + " " + info.testVar + "{};");
            EmitLine("bool " + info.matchedVar + " = false;");
        }
    }

    inline void CodeGenerator::CollectFileScopeData(const TranslationUnit &tu) {
        dataItems.clear();
        dataLabelOffsets.clear();

        std::function<void(const Stmt &)> collect = [&](const Stmt &s) {
            if (auto *label = dynamic_cast<const LabelStmt *>(&s)) {
                // RESTORE label points to the next DATA item following the label.
                dataLabelOffsets[label->label] = dataItems.size();
            } else if (auto *data = dynamic_cast<const DataStmt *>(&s)) {
                for (const auto &item : data->items) {
                    dataItems.push_back(item);
                }
            } else if (auto *block = dynamic_cast<const BlockStmt *>(&s)) {
                for (const StmtPtr &child : block->body) {
                    if (child) {
                        collect(*child);
                    }
                }
            } else if (auto *ifStmt = dynamic_cast<const IfStmt *>(&s)) {
                for (const auto &branch : ifStmt->branches) {
                    if (branch.body) {
                        collect(*branch.body);
                    }
                }
            } else if (auto *sel = dynamic_cast<const SelectStmt *>(&s)) {
                for (const auto &caseClause : sel->cases) {
                    if (caseClause.body) {
                        collect(*caseClause.body);
                    }
                }
            } else if (auto *forStmt = dynamic_cast<const ForStmt *>(&s)) {
                if (forStmt->body) {
                    collect(*forStmt->body);
                }
            } else if (auto *doLoop = dynamic_cast<const DoLoopStmt *>(&s)) {
                if (doLoop->body) {
                    collect(*doLoop->body);
                }
            } else if (auto *whileStmt = dynamic_cast<const WhileStmt *>(&s)) {
                if (whileStmt->body) {
                    collect(*whileStmt->body);
                }
            } else if (auto *sub = dynamic_cast<const SubDefStmt *>(&s)) {
                if (sub->body) {
                    collect(*sub->body);
                }
            } else if (auto *func = dynamic_cast<const FunctionDefStmt *>(&s)) {
                if (func->body) {
                    collect(*func->body);
                }
            }
        };

        for (const StmtPtr &stmt : tu.statements) {
            if (stmt) {
                collect(*stmt);
            }
        }
    }

    inline void CodeGenerator::CollectModuleConstants(const TranslationUnit &tu) {
        std::function<void(const Stmt &)> scan = [&](const Stmt &stmt) {
            if (auto *cst = dynamic_cast<const ConstStmt *>(&stmt)) {
                GenConst(*cst);
            } else if (auto *block = dynamic_cast<const BlockStmt *>(&stmt)) {
                for (const auto &s : block->body) {
                    if (s) {
                        scan(*s);
                    }
                }
            } else if (auto *ifStmt = dynamic_cast<const IfStmt *>(&stmt)) {
                for (const auto &branch : ifStmt->branches) {
                    if (branch.body) {
                        scan(*branch.body);
                    }
                }
            } else if (auto *sel = dynamic_cast<const SelectStmt *>(&stmt)) {
                for (const auto &caseClause : sel->cases) {
                    if (caseClause.body) {
                        scan(*caseClause.body);
                    }
                }
            } else if (auto *forStmt = dynamic_cast<const ForStmt *>(&stmt)) {
                if (forStmt->body) {
                    scan(*forStmt->body);
                }
            } else if (auto *doLoop = dynamic_cast<const DoLoopStmt *>(&stmt)) {
                if (doLoop->body) {
                    scan(*doLoop->body);
                }
            } else if (auto *whileStmt = dynamic_cast<const WhileStmt *>(&stmt)) {
                if (whileStmt->body) {
                    scan(*whileStmt->body);
                }
            }
        };
        for (const auto &stmt : tu.statements) {
            if (stmt && !dynamic_cast<const SubDefStmt *>(stmt.get()) && !dynamic_cast<const FunctionDefStmt *>(stmt.get())) {
                scan(*stmt);
            }
        }
    }

    inline void CodeGenerator::EmitDataArrays() {
        if (dataItems.empty()) {
            return;
        }

        // Emit all DATA items as a single byte buffer.
        EmitLine("static const unsigned char __qbx_data_buffer[] = {");
        size_t emitted = 0;
        for (const auto &item : dataItems) {
            for (char c : item) {
                unsigned char byte = static_cast<unsigned char>(c);
                if (emitted % 12 == 0) {
                    if (emitted > 0) {
                        Emit(",\n");
                    }
                } else {
                    Emit(", ");
                }
                std::ostringstream cell;
                cell << "0x" << std::hex << std::uppercase << static_cast<int32_t>(byte);
                Emit(cell.str());
                ++emitted;
            }
        }
        if (emitted > 0) {
            Emit("\n");
        }
        EmitLine("};");

        // Emit the offset table (N+1 entries for N items).
        EmitLine("static const size_t __qbx_data_offsets[] = {");
        size_t offset = 0;
        for (size_t i = 0; i <= dataItems.size(); ++i) {
            if (i % 16 == 0) {
                if (i > 0) {
                    Emit(",\n");
                }
            } else {
                Emit(", ");
            }
            Emit(std::to_string(offset));
            if (i < dataItems.size()) {
                offset += dataItems[i].size();
            }
        }
        Emit("\n");
        EmitLine("};");
    }

    inline void CodeGenerator::EmitFileScopeData() {
        if (dataItems.empty()) {
            return;
        }
        EmitLine("QBX::DataStore::SetData(reinterpret_cast<const char *>(__qbx_data_buffer), __qbx_data_offsets, " + std::to_string(dataItems.size()) + ");");
    }

    inline void CodeGenerator::CollectLabels(const Stmt &stmt) {
        if (auto *label = dynamic_cast<const LabelStmt *>(&stmt)) {
            currentProcLabels.insert(label->label);
            return;
        }
        if (auto *block = dynamic_cast<const BlockStmt *>(&stmt)) {
            for (const StmtPtr &s : block->body) {
                if (s)
                    CollectLabels(*s);
            }
            return;
        }
        if (auto *ifStmt = dynamic_cast<const IfStmt *>(&stmt)) {
            for (const auto &branch : ifStmt->branches) {
                if (branch.body)
                    CollectLabels(*branch.body);
            }
            return;
        }
        if (auto *sel = dynamic_cast<const SelectStmt *>(&stmt)) {
            for (const auto &caseClause : sel->cases) {
                if (caseClause.body)
                    CollectLabels(*caseClause.body);
            }
            return;
        }
        if (auto *doLoop = dynamic_cast<const DoLoopStmt *>(&stmt)) {
            if (doLoop->body)
                CollectLabels(*doLoop->body);
            return;
        }
        if (auto *whl = dynamic_cast<const WhileStmt *>(&stmt)) {
            if (whl->body)
                CollectLabels(*whl->body);
            return;
        }
        if (auto *forStmt = dynamic_cast<const ForStmt *>(&stmt)) {
            if (forStmt->body)
                CollectLabels(*forStmt->body);
            return;
        }
    }

    inline void CodeGenerator::CollectLocalVariables(const Stmt &stmt) {
        // First collect explicit DIM/STATIC declarations so their resolved
        // types are available when collecting expression usages.
        if (auto *dim = dynamic_cast<const DimStmt *>(&stmt)) {
            for (const DimDecl &decl : dim->decls) {
                if (decl.memberObject)
                    continue;
                SymbolKind declKind = decl.dimensions.empty() ? SymbolKind::Variable : SymbolKind::Array;
                Symbol *declSymbol = symbols.Lookup(decl.name, declKind);
                if (!declSymbol && symbols.RootScope()) {
                    declSymbol = symbols.RootScope()->LookupLocal(decl.name, declKind);
                }
                // Module-level DIM / DIM SHARED variables are declared in EmitPreamble as
                // globals; do not collect them as main() locals.  SUB/FUNCTION locals are
                // declared in child scopes and should still be collected.
                if (declSymbol && (declSymbol->isShared ||
                                   (symbols.RootScope() && symbols.RootScope()->LookupLocal(CanonicalSymbolName(decl.name), declKind) == declSymbol))) {
                    continue;
                }

                TypeRef storageType;
                if (declSymbol && declSymbol->type) {
                    storageType = *declSymbol->type;
                } else if (decl.resolvedType) {
                    storageType = *decl.resolvedType;
                } else {
                    storageType = decl.type.kind != TypeRef::Kind::Unknown ? decl.type : *BuiltinType::Single();
                }

                std::string typeName = storageType.CppTypeName();
                std::string varName = MangleVar(decl.name, storageType);

                LocalVarInfo info;
                info.name = varName;
                info.baseName = CanonicalSymbolName(decl.name);
                info.type = typeName;
                info.typeRef = types.Intern(storageType);
                info.isFixedArray = storageType.IsFixedArray();
                info.isStatic = decl.isStatic || currentProcIsStatic;

                // Avoid duplicate declarations
                if (std::none_of(functionLocalVariables.begin(), functionLocalVariables.end(),
                                 [&](const LocalVarInfo &existing) { return existing.name == varName; })) {
                    functionLocalVariables.push_back(std::move(info));
                }
            }
        }
        // Then walk expressions and child statements.
        CollectStmtExpressions(stmt);
    }

    inline void CodeGenerator::CollectStmtExpressions(const Stmt &stmt) {
        auto collectExpr = [this](const ExprPtr &expr) {
            if (expr) {
                CollectExprVariables(*expr);
            }
        };
        auto collectStmt = [this](const StmtPtr &s) {
            if (s) {
                CollectLocalVariables(*s);
            }
        };
        auto collectDimDecl = [&](const DimDecl &decl) {
            for (const auto &spec : decl.dimensions) {
                if (spec.lower.has_value()) {
                    collectExpr(spec.lower.value());
                }
                collectExpr(spec.upper);
            }
            if (decl.initializer.has_value()) {
                collectExpr(decl.initializer.value());
            }
        };

        if (auto *block = dynamic_cast<const BlockStmt *>(&stmt)) {
            for (const auto &child : block->body) {
                collectStmt(child);
            }
            return;
        }

        if (auto *ifStmt = dynamic_cast<const IfStmt *>(&stmt)) {
            for (const auto &branch : ifStmt->branches) {
                collectExpr(branch.condition);
                collectStmt(branch.body);
            }
            return;
        }

        if (auto *sel = dynamic_cast<const SelectStmt *>(&stmt)) {
            collectExpr(sel->testExpr);
            for (const auto &caseClause : sel->cases) {
                for (const auto &range : caseClause.ranges) {
                    collectExpr(range.low);
                    if (range.high.has_value()) {
                        collectExpr(range.high.value());
                    }
                }
                collectStmt(caseClause.body);
            }
            return;
        }

        if (auto *forStmt = dynamic_cast<const ForStmt *>(&stmt)) {
            std::shared_ptr<TypeRef> loopType = forStmt->varType ? forStmt->varType : TypeRefFromSuffix(forStmt->var);
            CollectLocalVariable(forStmt->var, loopType, false, 0);
            collectExpr(forStmt->start);
            collectExpr(forStmt->limit);
            if (forStmt->step.has_value()) {
                collectExpr(forStmt->step.value());
            }
            collectStmt(forStmt->body);
            return;
        }

        if (auto *doLoop = dynamic_cast<const DoLoopStmt *>(&stmt)) {
            if (doLoop->preCondition.has_value()) {
                collectExpr(doLoop->preCondition.value());
            }
            if (doLoop->postCondition.has_value()) {
                collectExpr(doLoop->postCondition.value());
            }
            collectStmt(doLoop->body);
            return;
        }

        if (auto *whileStmt = dynamic_cast<const WhileStmt *>(&stmt)) {
            collectExpr(whileStmt->condition);
            collectStmt(whileStmt->body);
            return;
        }

        if (auto *assign = dynamic_cast<const AssignStmt *>(&stmt)) {
            collectExpr(assign->lvalue);
            collectExpr(assign->rvalue);
            return;
        }

        if (auto *call = dynamic_cast<const CallStmt *>(&stmt)) {
            for (const auto &arg : call->args) {
                collectExpr(arg);
            }
            return;
        }

        if (auto *print = dynamic_cast<const PrintStmt *>(&stmt)) {
            if (print->fileNum.has_value()) {
                collectExpr(print->fileNum.value());
            }
            if (print->isUsing && print->usingFmt.has_value()) {
                collectExpr(print->usingFmt.value());
            }
            for (const auto &item : print->items) {
                collectExpr(item.expr);
            }
            return;
        }

        if (auto *input = dynamic_cast<const InputStmt *>(&stmt)) {
            if (input->fileNum.has_value()) {
                collectExpr(input->fileNum.value());
            }
            if (input->prompt.has_value()) {
                collectExpr(input->prompt.value());
            }
            for (const auto &target : input->targets) {
                collectExpr(target);
            }
            return;
        }

        if (auto *open = dynamic_cast<const OpenStmt *>(&stmt)) {
            collectExpr(open->fileName);
            if (open->fileNum.has_value()) {
                collectExpr(open->fileNum.value());
            }
            if (open->recLen.has_value()) {
                collectExpr(open->recLen.value());
            }
            return;
        }

        if (auto *close = dynamic_cast<const CloseStmt *>(&stmt)) {
            for (const auto &fileNum : close->fileNums) {
                collectExpr(fileNum);
            }
            return;
        }

        if (auto *lineStmt = dynamic_cast<const LineStmt *>(&stmt)) {
            collectExpr(lineStmt->start.x);
            collectExpr(lineStmt->start.y);
            collectExpr(lineStmt->end.x);
            collectExpr(lineStmt->end.y);
            collectExpr(lineStmt->color);
            return;
        }

        if (auto *circle = dynamic_cast<const CircleStmt *>(&stmt)) {
            collectExpr(circle->center.x);
            collectExpr(circle->center.y);
            collectExpr(circle->radius);
            collectExpr(circle->color);
            collectExpr(circle->startAngle);
            collectExpr(circle->endAngle);
            collectExpr(circle->aspect);
            return;
        }

        if (auto *paint = dynamic_cast<const PaintStmt *>(&stmt)) {
            collectExpr(paint->center.x);
            collectExpr(paint->center.y);
            collectExpr(paint->fill);
            collectExpr(paint->border);
            return;
        }

        if (auto *pset = dynamic_cast<const PsetStmt *>(&stmt)) {
            collectExpr(pset->point.x);
            collectExpr(pset->point.y);
            collectExpr(pset->color);
            return;
        }

        if (auto *getPut = dynamic_cast<const GetPutStmt *>(&stmt)) {
            if (getPut->isGraphics) {
                collectExpr(getPut->start.x);
                collectExpr(getPut->start.y);
                if (getPut->isGet) {
                    collectExpr(getPut->end.x);
                    collectExpr(getPut->end.y);
                }
                collectExpr(getPut->array);
            } else {
                collectExpr(getPut->fileNum);
                if (getPut->recNum.has_value()) {
                    collectExpr(getPut->recNum.value());
                }
                collectExpr(getPut->variable);
            }
            return;
        }

        if (auto *readStmt = dynamic_cast<const ReadStmt *>(&stmt)) {
            for (const auto &target : readStmt->targets) {
                collectExpr(target);
            }
            return;
        }

        if (auto *dataStmt = dynamic_cast<const DataStmt *>(&stmt)) {
            // DATA items are raw source strings with no expressions to collect.
            (void)dataStmt;
            return;
        }

        if (auto *eraseStmt = dynamic_cast<const EraseStmt *>(&stmt)) {
            for (const auto &item : eraseStmt->arrays) {
                collectExpr(item.index);
                collectExpr(item.memberObject);
            }
            return;
        }

        if (auto *onGoto = dynamic_cast<const OnGotoStmt *>(&stmt)) {
            collectExpr(onGoto->selector);
            return;
        }

        if (auto *swapStmt = dynamic_cast<const SwapStmt *>(&stmt)) {
            collectExpr(swapStmt->a);
            collectExpr(swapStmt->b);
            return;
        }

        if (auto *endStmt = dynamic_cast<const EndStmt *>(&stmt)) {
            if (endStmt->exitCode.has_value()) {
                collectExpr(endStmt->exitCode.value());
            }
            return;
        }

        if (auto *sysStmt = dynamic_cast<const SystemStmt *>(&stmt)) {
            if (sysStmt->exitCode.has_value()) {
                collectExpr(sysStmt->exitCode.value());
            }
            return;
        }

        if (auto *runStmt = dynamic_cast<const RunStmt *>(&stmt)) {
            collectExpr(runStmt->filespec);
            collectExpr(runStmt->commandParams);
            return;
        }

        if (auto *chainStmt = dynamic_cast<const ChainStmt *>(&stmt)) {
            collectExpr(chainStmt->moduleName);
            collectExpr(chainStmt->commandParams);
            return;
        }

        if (auto *errStmt = dynamic_cast<const ErrorStmt *>(&stmt)) {
            collectExpr(errStmt->code);
            return;
        }

        if (auto *dim = dynamic_cast<const DimStmt *>(&stmt)) {
            for (const auto &decl : dim->decls) {
                collectDimDecl(decl);
            }
            return;
        }

        if (auto *common = dynamic_cast<const CommonStmt *>(&stmt)) {
            for (const auto &decl : common->vars) {
                collectDimDecl(decl);
            }
            return;
        }

        if (dynamic_cast<const SharedStmt *>(&stmt)) {
            // SHARED variables reference module-level globals, so they
            // do not create local C++ variables.
            return;
        }

        if (auto *cst = dynamic_cast<const ConstStmt *>(&stmt)) {
            collectExpr(cst->value);
            return;
        }

        if (auto *midStmt = dynamic_cast<const MidStmt *>(&stmt)) {
            collectExpr(midStmt->target);
            collectExpr(midStmt->start);
            collectExpr(midStmt->length);
            collectExpr(midStmt->value);
            return;
        }

        if (auto *ascStmt = dynamic_cast<const AscStmt *>(&stmt)) {
            collectExpr(ascStmt->target);
            collectExpr(ascStmt->position);
            collectExpr(ascStmt->value);
            return;
        }

        if (auto *lset = dynamic_cast<const LSetStmt *>(&stmt)) {
            collectExpr(lset->target);
            collectExpr(lset->value);
            return;
        }

        if (auto *field = dynamic_cast<const FieldStmt *>(&stmt)) {
            collectExpr(field->fileNum);
            for (const auto &item : field->fields) {
                collectExpr(item.width);
            }
            return;
        }

        if (auto *outStmt = dynamic_cast<const OutStmt *>(&stmt)) {
            collectExpr(outStmt->port);
            collectExpr(outStmt->data);
            return;
        }
    }

    inline void CodeGenerator::CollectExprVariables(const Expr &expr) {
        if (auto *lit = dynamic_cast<const IntLiteralExpr *>(&expr)) {
            (void)lit;
            return;
        }
        if (auto *lit = dynamic_cast<const FloatLiteralExpr *>(&expr)) {
            (void)lit;
            return;
        }
        if (auto *lit = dynamic_cast<const StringLiteralExpr *>(&expr)) {
            (void)lit;
            return;
        }
        if (auto *lit = dynamic_cast<const TypeLiteralExpr *>(&expr)) {
            (void)lit;
            return;
        }

        if (auto *var = dynamic_cast<const VariableExpr *>(&expr)) {
            CollectLocalVariable(var->name, var->type, false, 0);
            return;
        }

        if (auto *call = dynamic_cast<const CallExpr *>(&expr)) {
            std::shared_ptr<TypeRef> elemType = call->type ? call->type : BuiltinType::Single();
            std::size_t dims = call->args.empty() ? 1 : call->args.size();
            CollectLocalVariable(call->name, elemType, true, dims);
            for (const auto &arg : call->args) {
                if (arg) {
                    CollectExprVariables(*arg);
                }
            }
            return;
        }

        if (auto *idx = dynamic_cast<const IndexExpr *>(&expr)) {
            if (idx->object) {
                CollectExprVariables(*idx->object);
            }
            for (const auto &i : idx->indices) {
                if (i) {
                    CollectExprVariables(*i);
                }
            }
            return;
        }

        if (auto *mem = dynamic_cast<const MemberExpr *>(&expr)) {
            if (mem->object) {
                CollectExprVariables(*mem->object);
            }
            return;
        }

        if (auto *unary = dynamic_cast<const UnaryExpr *>(&expr)) {
            if (unary->operand) {
                CollectExprVariables(*unary->operand);
            }
            return;
        }

        if (auto *bin = dynamic_cast<const BinaryExpr *>(&expr)) {
            if (bin->left) {
                CollectExprVariables(*bin->left);
            }
            if (bin->right) {
                CollectExprVariables(*bin->right);
            }
            return;
        }

        if (auto *cast = dynamic_cast<const CastExpr *>(&expr)) {
            if (cast->inner) {
                CollectExprVariables(*cast->inner);
            }
            return;
        }
    }

    inline void CodeGenerator::CollectLocalVariable(std::string_view name, std::shared_ptr<TypeRef> typeRef, bool isArray, std::size_t arrayDims) {
        if (name.empty()) {
            return;
        }

        if (symbols.LookupSubOrFunction(name)) {
            return;
        }
        std::string canonicalName = CanonicalSymbolName(name);
        if (Builtins::Get().Lookup(canonicalName)) {
            return;
        }

        std::shared_ptr<TypeRef> varType = typeRef;
        if (!varType || varType->kind == TypeRef::Kind::Unknown) {
            varType = TypeRefFromSuffix(name);
            if (!varType) {
                varType = BuiltinType::Single();
            }
        }

        if (isArray && arrayDims > 0) {
            std::vector<TypeRef::Dimension> dims;
            dims.reserve(arrayDims);
            for (std::size_t i = 0; i < arrayDims; ++i) {
                dims.push_back(TypeRef::Dimension{0, 10});
            }
            varType = types.MakeArray(varType, std::move(dims), false);
        }

        std::string mangled = MangleVar(name, *varType);

        // Avoid duplicates in the current function's locals (including parameters).
        if (std::any_of(functionLocalVariables.begin(), functionLocalVariables.end(), [&](const LocalVarInfo &existing) { return existing.name == mangled; })) {
            return;
        }

        // A known global/root symbol only blocks collection if it maps to the same
        // emitted C++ variable.  A scalar and an array with the same base name are
        // distinct variables in QB (e.g. DIM B(63) and B = 0 are separate).
        if (symbols.RootScope()) {
            // A known global/root symbol only blocks collection if it maps to the same
            // emitted C++ variable.  A scalar and an array with the same base name are
            // distinct variables in QB (e.g. DIM B(63) and B = 0 are separate), so look
            // up the exact kind (especially Array) rather than relying on PickBest.
            Symbol *rootSymbol = symbols.RootScope()->LookupLocal(CanonicalSymbolName(name));
            if (rootSymbol && rootSymbol->type && MangleVar(name, *rootSymbol->type) == mangled) {
                return;
            }

            // Also block if an array with the same emitted name is declared at root,
            // even when a scalar with the same base name exists and would be picked first.
            Symbol *rootArraySymbol = symbols.RootScope()->LookupLocal(CanonicalSymbolName(name), SymbolKind::Array);
            if (rootArraySymbol && rootArraySymbol->type && MangleVar(name, *rootArraySymbol->type) == mangled) {
                return;
            }

            // Constants are global and cannot be shadowed by a local variable.
            // Block collection when the exact name, the suffix-stripped base, or any
            // suffixed variant is a constant that maps to the same emitted variable.
            if (rootSymbol && rootSymbol->kind == SymbolKind::Constant) {
                return;
            }
            std::string baseName(StripTypeSuffix(name));
            if (baseName != name) {
                Symbol *baseSymbol = symbols.RootScope()->LookupLocal(CanonicalSymbolName(baseName));
                if (baseSymbol && baseSymbol->kind == SymbolKind::Constant && baseSymbol->type && MangleVar(baseName, *baseSymbol->type) == mangled) {
                    return;
                }
            }
            for (std::string_view suffix : kQbLookupSuffixes) {
                std::string candidate = baseName + std::string(suffix);
                Symbol *candidateSymbol = symbols.RootScope()->LookupLocal(CanonicalSymbolName(candidate));
                if (candidateSymbol && candidateSymbol->kind == SymbolKind::Constant && candidateSymbol->type &&
                    MangleVar(baseName, *candidateSymbol->type) == mangled) {
                    return;
                }
            }
        }

        LocalVarInfo info;
        info.name = mangled;
        info.baseName = CanonicalSymbolName(name);
        info.type = varType->CppTypeName();
        info.typeRef = varType;
        info.isFixedArray = varType->IsFixedArray();
        info.isStatic = currentProcIsStatic;

        functionLocalVariables.push_back(std::move(info));
    }

    inline bool CodeGenerator::IsParameterName(std::string_view name) const {
        return currentProcParamNames.count(CanonicalSymbolName(name)) > 0;
    }

    inline bool CodeGenerator::IsGlobalOrKnownName(std::string_view name) const {
        if (name.empty() || !symbols.RootScope()) {
            return false;
        }
        std::string canonical = CanonicalSymbolName(name);
        return symbols.RootScope()->LookupLocal(canonical) != nullptr;
    }

    inline std::shared_ptr<TypeRef> CodeGenerator::FindLocalArrayType(std::string_view name) const {
        for (const auto &info : functionLocalVariables) {
            if (info.typeRef && info.typeRef->IsArray() && info.name == MangleVar(name, *info.typeRef)) {
                return info.typeRef;
            }
        }
        return nullptr;
    }

    inline void CodeGenerator::EmitLocalVariablePrologue() {
        // Emit all local variables at function scope before any labels.
        // This avoids clang's indirect-goto static analysis complaining about
        // jumps past variable initialization.
        std::vector<std::string> emittedVars;
        for (const auto &info : functionLocalVariables) {
            if (std::find(emittedVars.begin(), emittedVars.end(), info.name) != emittedVars.end()) {
                continue;
            }
            emittedVars.push_back(info.name);
            if (info.isParam) {
                // The parameter variable itself is declared in the signature.
                continue;
            }
            if (info.isStatic) {
                EmitLine("static " + info.type + " " + info.name + "{};");
            } else {
                EmitLine(info.type + " " + info.name + "{};");
            }
        }
    }

    inline void CodeGenerator::GenDeclare(const DeclareStmt &) {}

    inline void CodeGenerator::GenDraw(const DrawStmt &draw) {
        if (draw.command) {
            EmitLine("QBX::Graphics::Draw(" + GenExpr(*draw.command) + ");");
        }
    }

    inline void CodeGenerator::GenPrint(const PrintStmt &print) {
        if (print.isLprint && !print.isEcho)
            EmitLine("QBX::Console::SetLprintMode(true);");
        if (print.isWrite) {
            EmitLine("{");
            {
                EmitLine("QBX::DString __qbc_write_text;");
                for (size_t i = 0; i < print.items.size(); ++i) {
                    const PrintItem &item = print.items[i];
                    if (!item.expr) {
                        continue;
                    }
                    std::string itemExpr = GenExpr(*item.expr);
                    if (item.expr->type && item.expr->type->IsString()) {
                        EmitLine("__qbc_write_text = (__qbc_write_text + QBX::DString(\"\\\"\") + " + itemExpr + " + QBX::DString(\"\\\"\"));");
                    } else {
                        EmitLine("__qbc_write_text = (__qbc_write_text + QBX::DString::ToStr(static_cast<double>(" + itemExpr + ")));");
                    }
                    if (item.sep == PrintItem::Separator::Comma) {
                        EmitLine("__qbc_write_text = (__qbc_write_text + QBX::DString(\",\"));");
                    }
                }
                bool newline = true;
                if (!print.items.empty() && print.items.back().sep != PrintItem::Separator::None) {
                    newline = false;
                }
                if (print.fileNum.has_value() && print.fileNum.value()) {
                    std::string fileExpr = "static_cast<int64_t>(" + GenExpr(*print.fileNum.value()) + ")";
                    EmitLine("QBX::FileIO::Print(" + fileExpr + ", __qbc_write_text, " + (newline ? "true" : "false") + ");");
                } else {
                    EmitLine("QBX::Console::Print(__qbc_write_text, " + std::string(newline ? "true" : "false") + ");");
                }
            }
            EmitLine("}");
            if (print.isLprint && !print.isEcho)
                EmitLine("QBX::Console::SetLprintMode(false);");
            return;
        }

        const std::string printFunc = print.isEcho ? "QBX::Console::Echo" : "QBX::Console::Print";
        const std::string tabFunc = print.isEcho ? "QBX::Console::EchoTab" : "QBX::Console::PrintTab";
        const std::string spcFunc = print.isEcho ? "QBX::Console::EchoSpc" : "QBX::Console::PrintSpc";
        const std::string newlineFunc = print.isEcho ? "QBX::Console::EchoNewline" : "QBX::Console::PrintNewline";

        auto emitPrintDirective = [&](const Expr &expr) -> bool {
            auto *callExpr = dynamic_cast<const CallExpr *>(&expr);
            if (!callExpr) {
                return false;
            }
            if (callExpr->builtinId == BuiltinId::Spc && callExpr->args.size() == 1) {
                EmitLine(spcFunc + "(static_cast<int64_t>(" + GenExpr(*callExpr->args[0]) + "));");
                return true;
            }
            if (callExpr->builtinId == BuiltinId::Tab) {
                if (callExpr->args.empty()) {
                    EmitLine(tabFunc + "();");
                } else {
                    EmitLine(tabFunc + "(static_cast<int64_t>(" + GenExpr(*callExpr->args[0]) + "));");
                }
                return true;
            }
            return false;
        };

        const bool hasFileNum = print.fileNum.has_value() && print.fileNum.value();

        if (print.isUsing && print.usingFmt.has_value() && print.usingFmt.value()) {
            std::string formatExpr = GenExpr(*print.usingFmt.value());

            EmitLine("{");
            {
                if (hasFileNum) {
                    EmitLine("const int64_t __qbc_file_num = static_cast<int64_t>(" + GenExpr(*print.fileNum.value()) + ");");
                }
                EmitLine("QBX::DString __printUsingText;");
                EmitLine("int32_t __printUsingPos = 0;");

                for (const PrintItem &item : print.items) {
                    if (item.expr) {
                        if (hasFileNum) {
                            if (auto *callExpr = dynamic_cast<const CallExpr *>(item.expr.get())) {
                                if (callExpr->builtinId == BuiltinId::Spc && callExpr->args.size() == 1) {
                                    EmitLine("{ const int64_t __spcN = static_cast<int64_t>(" + GenExpr(*callExpr->args[0]) +
                                             "); if (__spcN > 0) __printUsingText = (__printUsingText + "
                                             "QBX::DString(std::string(static_cast<std::size_t>(__spcN), ' '))); }");
                                    continue;
                                }
                                if (callExpr->builtinId == BuiltinId::Tab) {
                                    if (!callExpr->args.empty() && callExpr->args[0]) {
                                        EmitLine("{ const int64_t __tabCol = static_cast<int64_t>(" + GenExpr(*callExpr->args[0]) +
                                                 "); const int64_t __curCol = __printUsingText.Length(); if (__tabCol > __curCol + 1) __printUsingText = "
                                                 "(__printUsingText + QBX::DString(std::string(static_cast<std::size_t>(__tabCol - __curCol - 1), ' '))); }");
                                    }
                                    continue;
                                }
                            }
                        } else if (emitPrintDirective(*item.expr)) {
                            EmitLine("if (__printUsingText.Length() > 0) " + printFunc + "(__printUsingText, false);");
                            EmitLine("__printUsingText = QBX::DString(\"\");");
                            continue;
                        }

                        std::string itemExpr = GenExpr(*item.expr);
                        TypeRef::Kind itemKind = item.expr->type ? item.expr->type->kind : TypeRef::Kind::Unknown;

                        switch (itemKind) {
                        case TypeRef::Kind::Single:
                            EmitLine("__printUsingPos = QBX::Format::PrintUsingSingle(" + formatExpr + ", static_cast<float>(" + itemExpr +
                                     "), __printUsingPos, __printUsingText);");
                            break;
                        case TypeRef::Kind::Double:
                            EmitLine("__printUsingPos = QBX::Format::PrintUsingDouble(" + formatExpr + ", static_cast<double>(" + itemExpr +
                                     "), __printUsingPos, __printUsingText);");
                            break;
                        case TypeRef::Kind::Float:
                            EmitLine("__printUsingPos = QBX::Format::PrintUsingFloat(" + formatExpr + ", static_cast<long double>(" + itemExpr +
                                     "), __printUsingPos, __printUsingText);");
                            break;
                        case TypeRef::Kind::UnsignedByte:
                        case TypeRef::Kind::UnsignedInteger:
                        case TypeRef::Kind::UnsignedLong:
                        case TypeRef::Kind::UnsignedInteger64:
                        case TypeRef::Kind::UnsignedOffset:
                        case TypeRef::Kind::UnsignedBit:
                            EmitLine("__printUsingPos = QBX::Format::PrintUsingUnsigned64(" + formatExpr + ", static_cast<uint64_t>(" + itemExpr +
                                     "), __printUsingPos, __printUsingText);");
                            break;
                        case TypeRef::Kind::Integer:
                        case TypeRef::Kind::Long:
                        case TypeRef::Kind::Integer64:
                        case TypeRef::Kind::Byte:
                        case TypeRef::Kind::Offset:
                        case TypeRef::Kind::Bit:
                            EmitLine("__printUsingPos = QBX::Format::PrintUsingInteger64(" + formatExpr + ", static_cast<int64_t>(" + itemExpr +
                                     "), __printUsingPos, __printUsingText);");
                            break;
                        default:
                            EmitLine("__printUsingPos = QBX::Format::PrintUsing(" + formatExpr + ", __printUsingPos, __printUsingText, " + itemExpr + ");");
                            break;
                        }
                    }

                    if (item.sep == PrintItem::Separator::Comma) {
                        if (hasFileNum) {
                            EmitLine("__printUsingText = (__printUsingText + QBX::DString(\" \"));");
                        } else {
                            EmitLine("if (__printUsingText.Length() > 0) " + printFunc + "(__printUsingText, false);");
                            EmitLine(tabFunc + "();");
                            EmitLine("__printUsingText = QBX::DString(\"\");");
                        }
                    }
                }

                bool newline = true;
                if (!print.items.empty() && print.items.back().sep != PrintItem::Separator::None) {
                    newline = false;
                }
                if (hasFileNum) {
                    EmitLine("QBX::FileIO::Print(__qbc_file_num, __printUsingText, " + std::string(newline ? "true" : "false") + ");");
                } else {
                    EmitLine("if (__printUsingText.Length() > 0 || " + std::string(newline ? "true" : "false") + ") " + printFunc + "(__printUsingText, " +
                             std::string(newline ? "true" : "false") + ");");
                }
            }
            EmitLine("}");
            if (print.isLprint && !print.isEcho)
                EmitLine("QBX::Console::SetLprintMode(false);");
            return;
        }

        if (hasFileNum) {
            std::string fileExpr = "static_cast<int64_t>(" + GenExpr(*print.fileNum.value()) + ")";
            bool suppressNewline = !print.items.empty() && print.items.back().sep == PrintItem::Separator::Semicolon;

            EmitLine("{");
            {
                EmitLine("QBX::DString __qbc_file_print_text;");
                for (const PrintItem &item : print.items) {
                    if (!item.expr) {
                        continue;
                    }
                    std::string itemExpr = GenExpr(*item.expr);
                    if (item.expr->type && item.expr->type->IsString()) {
                        EmitLine("__qbc_file_print_text = (__qbc_file_print_text + " + itemExpr + ");");
                    } else {
                        EmitLine("__qbc_file_print_text = (__qbc_file_print_text + QBX::DString::Str(static_cast<double>(" + itemExpr + "), 0, 0));");
                    }
                    if (item.sep == PrintItem::Separator::Comma) {
                        EmitLine("__qbc_file_print_text = (__qbc_file_print_text + QBX::DString(\" \"));");
                    }
                }
                EmitLine("QBX::FileIO::Print(" + fileExpr + ", __qbc_file_print_text, " + (suppressNewline ? "false" : "true") + ");");
            }
            EmitLine("}");
            if (print.isLprint && !print.isEcho)
                EmitLine("QBX::Console::SetLprintMode(false);");
            return;
        }

        if (print.items.empty()) {
            EmitLine(newlineFunc + "();");
            if (print.isLprint && !print.isEcho)
                EmitLine("QBX::Console::SetLprintMode(false);");
            return;
        }
        for (size_t i = 0; i < print.items.size(); ++i) {
            const PrintItem &item = print.items[i];
            if (item.expr) {
                if (emitPrintDirective(*item.expr)) {
                    if ((i + 1 == print.items.size()) && item.sep == PrintItem::Separator::None) {
                        EmitLine(newlineFunc + "();");
                    }
                    continue;
                }
                bool newline = (i + 1 == print.items.size()) && item.sep == PrintItem::Separator::None;
                EmitLine(printFunc + "(" + GenExpr(*item.expr) + ", " + (newline ? "true" : "false") + ");");
            }
            if (item.sep == PrintItem::Separator::Comma) {
                EmitLine(tabFunc + "();");
            }
        }
        if (print.isLprint && !print.isEcho)
            EmitLine("QBX::Console::SetLprintMode(false);");
    }

    inline void CodeGenerator::GenOut(const OutStmt &out) {
        if (out.port)
            EmitLine("static_cast<void>(" + GenExpr(*out.port) + ");");
        if (out.data)
            EmitLine("static_cast<void>(" + GenExpr(*out.data) + ");");
        EmitLine("QBX::Error::Raise(QBX::Error::Code::FeatureRemoved);");
    }

    inline void CodeGenerator::GenRun(const RunStmt &run) {
        if (run.lineNumber.has_value()) {
            int32_t labelId = static_cast<int32_t>(EnsureErrorHandlerId(run.lineNumber.value()));
            EmitLine("throw QBX::System::RunRestartException(" + std::to_string(labelId) + ");");
            return;
        }
        if (run.filespec) {
            std::string fileExpr = GenExpr(*run.filespec);
            std::string paramExpr = run.commandParams ? GenExpr(*run.commandParams) : "QBX::DString(\"\")";
            EmitLine("QBX::System::RunProgram(" + fileExpr + ", " + paramExpr + ");");
            return;
        }
        EmitLine("throw QBX::System::RunRestartException(0);");
    }

    inline void CodeGenerator::GenChain(const ChainStmt &chain) {
        std::string modExpr = chain.moduleName ? GenExpr(*chain.moduleName) : "QBX::DString(\"\")";
        std::string paramExpr = chain.commandParams ? GenExpr(*chain.commandParams) : "QBX::DString(\"\")";
        EmitLine("QBX::System::Chain(" + modExpr + ", " + paramExpr + ");");
    }

    inline void CodeGenerator::GenInput(const InputStmt &input) {
        if (input.targets.empty()) {
            return;
        }

        EmitLine("{");
        {
            if (input.fileNum.has_value() && input.fileNum.value()) {
                std::string fileExpr = "static_cast<int64_t>(" + GenExpr(*input.fileNum.value()) + ")";
                EmitLine("{");
                {
                    EmitLine("QBX::DString __qbc_input_raw = QBX::FileIO::ReadLine(" + fileExpr + ");");
                    EmitLine("if (__qbc_input_raw.Length() > 0 || !QBX::FileIO::Eof(" + fileExpr + ")) {");
                    {
                        if (input.isLineInput) {
                            if (input.targets[0]) {
                                std::string targetExpr = GenExpr(*input.targets[0]);
                                EmitLine(targetExpr + " = __qbc_input_raw;");
                            }
                        } else {
                            EmitLine("std::istringstream __qbc_input_stream(__qbc_input_raw.Data());");
                            EmitLine("std::string __qbc_input_token;");
                            for (const auto &target : input.targets) {
                                if (!target) {
                                    continue;
                                }
                                EmitLine("{");
                                {
                                    EmitLine("QBX::DString __qbc_input_value = QBX::DString(\"\");");
                                    EmitLine("if (std::getline(__qbc_input_stream, __qbc_input_token, ',')) { __qbc_input_value = "
                                             "QBX::DString(__qbc_input_token); }");
                                    std::string targetExpr = GenExpr(*target);
                                    if (target->type && target->type->IsString()) {
                                        EmitLine(targetExpr + " = __qbc_input_value;");
                                    } else {
                                        std::string typeName = target->type ? target->type->CppTypeName() : "int32_t";
                                        EmitLine(targetExpr + " = static_cast<" + typeName + ">(QBX::DString::Val(__qbc_input_value));");
                                    }
                                }
                                EmitLine("}");
                            }
                        }
                    }
                    EmitLine("}");
                }
                EmitLine("}");
            } else {
                if (input.prompt.has_value() && input.prompt.value()) {
                    std::string promptExpr = GenExpr(*input.prompt.value());
                    EmitLine("QBX::Console::Print(std::string_view((" + promptExpr + ").Data()), false);");
                }
                EmitLine("QBX::Console::Print(std::string_view(\"? \"), false);");
                EmitLine("QBX::DString __qbc_input_line = QBX::Console::InputLine();");

                if (input.isLineInput) {
                    if (input.targets[0]) {
                        std::string targetExpr = GenExpr(*input.targets[0]);
                        EmitLine(targetExpr + " = __qbc_input_line;");
                    }
                } else {
                    EmitLine("std::string __qbc_input_text(__qbc_input_line.Data());");
                    EmitLine("std::istringstream __qbc_input_stream(__qbc_input_text);");
                    EmitLine("std::string __qbc_input_token;");
                    for (const auto &target : input.targets) {
                        if (!target) {
                            continue;
                        }
                        EmitLine("{");
                        {
                            EmitLine("QBX::DString __qbc_input_value = QBX::DString(\"\");");
                            EmitLine("if (std::getline(__qbc_input_stream, __qbc_input_token, ',')) { __qbc_input_value = QBX::DString(__qbc_input_token); }");
                            std::string targetExpr = GenExpr(*target);
                            if (target->type && target->type->IsString()) {
                                EmitLine(targetExpr + " = __qbc_input_value;");
                            } else {
                                std::string typeName = target->type ? target->type->CppTypeName() : "int32_t";
                                EmitLine(targetExpr + " = static_cast<" + typeName + ">(QBX::DString::Val(__qbc_input_value));");
                            }
                        }
                        EmitLine("}");
                    }
                }
            }
        }
        EmitLine("}");
    }

    inline void CodeGenerator::GenOpen(const OpenStmt &open) {
        if (!open.fileName || !open.fileNum) {
            return;
        }

        if (open.legacyModeExpr) {
            std::string recLen = (open.recLen.has_value() && open.recLen.value()) ? ("static_cast<int64_t>(" + GenExpr(*open.recLen.value()) + ")") : "-1";
            std::string hasRecLen = (open.recLen.has_value() && open.recLen.value()) ? "true" : "false";
            EmitLine("QBX::FileIO::OpenLegacyMode(static_cast<int64_t>(" + GenExpr(*open.fileNum.value()) + "), " + GenExpr(*open.fileName) + ".Data(), " +
                     GenExpr(*open.legacyModeExpr) + ", " + recLen + ", " + hasRecLen + ");");
            return;
        }

        std::string modeExpr = "QBX::FileIO::Mode::Input";
        switch (open.mode) {
        case TokenKind::KwOutput:
            modeExpr = "QBX::FileIO::Mode::Output";
            break;
        case TokenKind::KwAppend:
            modeExpr = "QBX::FileIO::Mode::Append";
            break;
        case TokenKind::KwBinary:
            modeExpr = "QBX::FileIO::Mode::Binary";
            break;
        case TokenKind::KwRandom:
            modeExpr = "QBX::FileIO::Mode::Random";
            break;
        case TokenKind::KwInput:
        default:
            break;
        }

        std::string recLen = (open.recLen.has_value() && open.recLen.value()) ? ("static_cast<int64_t>(" + GenExpr(*open.recLen.value()) + ")") : "-1";
        std::string hasRecLen = (open.recLen.has_value() && open.recLen.value()) ? "true" : "false";
        std::string accessExpr = "static_cast<QBX::FileIO::AccessMode>(" + std::to_string(static_cast<int32_t>(open.accessMode)) + ")";
        std::string shareExpr = "static_cast<QBX::FileIO::ShareMode>(" + std::to_string(static_cast<int32_t>(open.shareMode)) + ")";
        EmitLine("QBX::FileIO::Open(static_cast<int64_t>(" + GenExpr(*open.fileNum.value()) + "), " + GenExpr(*open.fileName) + ".Data(), " + modeExpr + ", " +
                 recLen + ", " + hasRecLen + ", " + accessExpr + ", " + shareExpr + ");");
    }

    inline void CodeGenerator::GenClose(const CloseStmt &close) {
        if (close.fileNums.empty()) {
            EmitLine("QBX::IO::CloseAll();");
            return;
        }

        for (const ExprPtr &fileNum : close.fileNums) {
            if (!fileNum) {
                continue;
            }
            EmitLine("QBX::IO::Close(static_cast<int64_t>(" + GenExpr(*fileNum) + "));");
        }
    }

    inline void CodeGenerator::GenCallStmt(const CallStmt &call) {
        switch (call.builtinId) {
        case BuiltinId::Signal: {
            if (!call.args.empty() && call.args[0]) {
                std::string sigStr = GenExpr(*call.args[0]);
                std::string pidStr = (call.args.size() > 1 && call.args[1]) ? GenExpr(*call.args[1]) : "0";
                EmitLine("QBX::Signal::Raise(static_cast<int64_t>(" + sigStr + "), static_cast<int64_t>(" + pidStr + "));");
            }
            return;
        }
        case BuiltinId::SetUEvent: {
            std::string channelStr = (!call.args.empty() && call.args[0]) ? GenExpr(*call.args[0]) : "1";
            EmitLine("QBX::UEvent::Trigger(static_cast<int64_t>(" + channelStr + "));");
            return;
        }
        case BuiltinId::Absolute: {
            for (const auto &arg : call.args) {
                if (arg) {
                    EmitLine("static_cast<void>(" + GenExpr(*arg) + ");");
                }
            }
            EmitLine("QBX::Error::Raise(QBX::Error::Code::FeatureRemoved);");
            return;
        }
        case BuiltinId::Wait: {
            for (const auto &arg : call.args) {
                if (arg) {
                    EmitLine("static_cast<void>(" + GenExpr(*arg) + ");");
                }
            }
            EmitLine("QBX::Error::Raise(QBX::Error::Code::FeatureRemoved);");
            return;
        }
        case BuiltinId::Poke: {
            if (call.args.size() >= 2 && call.args[0] && call.args[1]) {
                EmitLine("QBX::Memory::Poke(static_cast<uintptr_t>(" + GenExpr(*call.args[0]) + "), static_cast<uint8_t>(" + GenExpr(*call.args[1]) + "));");
            }
            return;
        }
        case BuiltinId::Seek: {
            if (call.args.size() >= 2 && call.args[0] && call.args[1]) {
                std::string fileNum = "static_cast<int64_t>(" + GenExpr(*call.args[0]) + ")";
                std::string pos = "static_cast<int64_t>(" + GenExpr(*call.args[1]) + ")";
                EmitLine("QBX::IO::Seek(" + fileNum + ", " + pos + ");");
            }
            return;
        }
        case BuiltinId::Ioctl: {
            if (call.args.size() >= 2 && call.args[0] && call.args[1]) {
                std::string fileNum = "static_cast<int64_t>(" + GenExpr(*call.args[0]) + ")";
                std::string cmd = GenExpr(*call.args[1]);
                EmitLine("QBX::IO::Ioctl(" + fileNum + ", " + cmd + ");");
            }
            return;
        }
        case BuiltinId::Chain: {
            std::string mod = (call.args.size() > 0 && call.args[0]) ? GenExpr(*call.args[0]) : "QBX::DString(\"\")";
            std::string params = (call.args.size() > 1 && call.args[1]) ? GenExpr(*call.args[1]) : "QBX::DString(\"\")";
            EmitLine("QBX::System::Chain(" + mod + ", " + params + ");");
            break;
        }
        case BuiltinId::Clear: {
            for (const auto &arg : call.args) {
                if (arg) {
                    EmitLine("static_cast<void>(" + GenExpr(*arg) + ");");
                }
            }
            EmitLine("QBX::IO::CloseAll();");
            EmitClearVariables();
            return;
        }
        case BuiltinId::Reset:
            EmitLine("QBX::IO::CloseAll();");
            return;
        case BuiltinId::FilesStmt: {
            if (!call.args.empty() && call.args[0]) {
                EmitLine("QBX::FileSystem::PrintFiles(" + GenExpr(*call.args[0]) + ".View());");
            } else {
                EmitLine("QBX::FileSystem::PrintFiles();");
            }
            return;
        }
        case BuiltinId::Pen: {
            if (!call.args.empty() && call.args[0]) {
                EmitLine("static_cast<void>(" + GenExpr(*call.args[0]) + ");");
            }
            EmitLine("QBX::Error::Raise(QBX::Error::Code::FeatureRemoved);");
            return;
        }
        case BuiltinId::Strig: {
            std::string idxStr = (!call.args.empty() && call.args[0]) ? GenExpr(*call.args[0]) : "-1";
            std::string modeStr = (call.args.size() > 1 && call.args[1]) ? GenExpr(*call.args[1]) : "1";
            EmitLine("QBX::Input::StrigControl(static_cast<int32_t>(" + idxStr + "), static_cast<int32_t>(" + modeStr + "));");
            return;
        }
        case BuiltinId::SetAlpha: {
            std::string alpha = GenExpr(*call.args[0]);
            std::string color1 = "std::nullopt";
            std::string color2 = "std::nullopt";
            std::string handle = "-1";

            if (call.args.size() > 1 && call.args[1]) {
                color1 = "static_cast<uint32_t>(" + GenExpr(*call.args[1]) + ")";
            }
            if (call.args.size() > 2 && call.args[2]) {
                color2 = "static_cast<uint32_t>(" + GenExpr(*call.args[2]) + ")";
            }
            if (call.args.size() > 3 && call.args[3]) {
                handle = "static_cast<int64_t>(" + GenExpr(*call.args[3]) + ")";
            }

            EmitLine("QBX::Graphics::SetAlpha(static_cast<uint8_t>(" + alpha + "), " + color1 + ", " + color2 + ", " + handle + ");");
            return;
        }
        case BuiltinId::ScreenMove: {
            if (call.args.size() == 1) {
                EmitLine("QBX::Graphics::ScreenMoveMiddle();");
            } else {
                EmitLine("QBX::Graphics::ScreenMove(static_cast<int32_t>(" + GenExpr(*call.args[0]) + "), static_cast<int32_t>(" + GenExpr(*call.args[1]) +
                         "));");
            }
            return;
        }

        case BuiltinId::ScreenPrint: {
            EmitLine("QBX::Graphics::ScreenPrint(" + GenExpr(*call.args[0]) + ");");
            return;
        }
        case BuiltinId::AcceptFileDrop: {
            std::string enabled = "true";
            if (!call.args.empty() && call.args[0]) {
                enabled = "static_cast<bool>(" + GenExpr(*call.args[0]) + ")";
            }
            EmitLine("QBX::Graphics::AcceptFileDrop(" + enabled + ");");
            return;
        }
        case BuiltinId::FinishDrop: {
            EmitLine("QBX::Graphics::FinishDrop();");
            return;
        }
        case BuiltinId::Blend: {
            std::string handle = !call.args.empty() && call.args[0] ? GenExpr(*call.args[0]) : "-1";
            EmitLine("QBX::Graphics::Blend(static_cast<int64_t>(" + handle + "));");
            return;
        }
        case BuiltinId::DontBlend: {
            std::string handle = !call.args.empty() && call.args[0] ? GenExpr(*call.args[0]) : "-1";
            EmitLine("QBX::Graphics::DontBlend(static_cast<int64_t>(" + handle + "));");
            return;
        }
        case BuiltinId::Resize: {
            if (!call.args.empty() && call.args[0]) {
                std::string mode = "static_cast<int32_t>(" + GenExpr(*call.args[0]) + ")";
                EmitLine("QBX::Graphics::SetResizeMode(" + mode + ");");
            }
            return;
        }
        case BuiltinId::Blink: {
            std::string enabled = "true";
            if (!call.args.empty() && call.args[0]) {
                enabled = "static_cast<bool>(" + GenExpr(*call.args[0]) + ")";
            }
            EmitLine("QBX::Graphics::Blink(" + enabled + ");");
            return;
        }
        case BuiltinId::Beep:
            EmitLine("QBX::Gui::Beep();");
            return;
        case BuiltinId::Delay: {
            std::string seconds = !call.args.empty() && call.args[0] ? GenExpr(*call.args[0]) : "0.0";
            EmitLine("QBX::Timer::Delay(static_cast<double>(" + seconds + "));");
            return;
        }
        case BuiltinId::Sleep: {
            std::string seconds = !call.args.empty() && call.args[0] ? GenExpr(*call.args[0]) : "0.0";
            EmitLine("QBX::Timer::Sleep(static_cast<double>(" + seconds + "));");
            return;
        }
        case BuiltinId::NotifyPopup: {
            std::string title = (call.args.size() > 0 && call.args[0]) ? GenExpr(*call.args[0]) : "QBX::DString()";
            std::string message = (call.args.size() > 1 && call.args[1]) ? GenExpr(*call.args[1]) : "QBX::DString()";
            std::string icon = (call.args.size() > 2 && call.args[2]) ? GenExpr(*call.args[2]) : "QBX::DString()";
            EmitLine("QBX::Gui::NotifyPopup(" + title + ", " + message + ", " + icon + ");");
            return;
        }
        case BuiltinId::MessageBox: {
            std::string title = (call.args.size() > 0 && call.args[0]) ? GenExpr(*call.args[0]) : "QBX::DString()";
            std::string message = (call.args.size() > 1 && call.args[1]) ? GenExpr(*call.args[1]) : "QBX::DString()";
            std::string icon = (call.args.size() > 2 && call.args[2]) ? GenExpr(*call.args[2]) : "QBX::DString()";
            EmitLine("(void)QBX::Gui::MessageBox(" + title + ", " + message + ", QBX::DString(\"ok\"), " + icon + ", 1);");
            return;
        }
        case BuiltinId::AllowFullscreen: {
            std::string mode = (call.args.size() > 0 && call.args[0]) ? GenExpr(*call.args[0]) : "3";
            std::string smooth = (call.args.size() > 1 && call.args[1]) ? GenExpr(*call.args[1]) : "2";
            EmitLine("QBX::Graphics::AllowFullscreen(static_cast<int32_t>(" + mode + "), static_cast<int32_t>(" + smooth + "));");
            return;
        }
        case BuiltinId::Fullscreen: {
            std::string mode = (call.args.size() > 0 && call.args[0]) ? GenExpr(*call.args[0]) : "0";
            std::string smooth = (call.args.size() > 1 && call.args[1]) ? GenExpr(*call.args[1]) : "0";
            EmitLine("QBX::Graphics::SetFullscreen(static_cast<int32_t>(" + mode + "), static_cast<int32_t>(" + smooth + "));");
            return;
        }
        case BuiltinId::AutoDisplay:
            EmitLine("QBX::Graphics::SetAutoDisplay(true);");
            return;
        case BuiltinId::Display:
            EmitLine("QBX::Graphics::SetAutoDisplay(false);");
            EmitLine("QBX::Graphics::Present();");
            return;
        case BuiltinId::DisplayOrder: {
            std::string layers;
            bool first = true;
            for (size_t i = 0; i < call.args.size(); ++i) {
                if (call.args[i]) {
                    if (!first) {
                        layers += ", ";
                    }
                    first = false;
                    layers += "static_cast<int32_t>(" + GenExpr(*call.args[i]) + ")";
                }
            }
            EmitLine("QBX::Graphics::DisplayOrder(" + layers + ");");
            return;
        }
        case BuiltinId::GlRender: {
            std::string mode = !call.args.empty() && call.args[0] ? GenExpr(*call.args[0]) : "0";
            EmitLine("QBX::Graphics::GlRender(static_cast<int32_t>(" + mode + "));");
            return;
        }
        case BuiltinId::SndClose: {
            std::string handle = !call.args.empty() && call.args[0] ? GenExpr(*call.args[0]) : "0";
            EmitLine("QBX::Audio::Close(static_cast<int64_t>(" + handle + "));");
            return;
        }
        case BuiltinId::SndPlay: {
            std::string handle = !call.args.empty() && call.args[0] ? GenExpr(*call.args[0]) : "0";
            EmitLine("QBX::Audio::Play(static_cast<int64_t>(" + handle + "));");
            return;
        }
        case BuiltinId::SndLoop: {
            std::string handle = !call.args.empty() && call.args[0] ? GenExpr(*call.args[0]) : "0";
            EmitLine("QBX::Audio::Loop(static_cast<int64_t>(" + handle + "));");
            return;
        }
        case BuiltinId::SndStop: {
            std::string handle = !call.args.empty() && call.args[0] ? GenExpr(*call.args[0]) : "0";
            EmitLine("QBX::Audio::Stop(static_cast<int64_t>(" + handle + "));");
            return;
        }
        case BuiltinId::SndPause: {
            std::string handle = !call.args.empty() && call.args[0] ? GenExpr(*call.args[0]) : "0";
            EmitLine("QBX::Audio::Pause(static_cast<int64_t>(" + handle + "));");
            return;
        }
        case BuiltinId::SndSetPos: {
            std::string handle = (call.args.size() > 0 && call.args[0]) ? GenExpr(*call.args[0]) : "0";
            std::string seconds = (call.args.size() > 1 && call.args[1]) ? GenExpr(*call.args[1]) : "0.0";
            EmitLine("QBX::Audio::SetPos(static_cast<int64_t>(" + handle + "), static_cast<double>(" + seconds + "));");
            return;
        }
        case BuiltinId::SndLimit: {
            std::string handle = (call.args.size() > 0 && call.args[0]) ? GenExpr(*call.args[0]) : "0";
            std::string seconds = (call.args.size() > 1 && call.args[1]) ? GenExpr(*call.args[1]) : "0.0";
            EmitLine("QBX::Audio::SetLimit(static_cast<int64_t>(" + handle + "), static_cast<double>(" + seconds + "));");
            return;
        }
        case BuiltinId::SndVol: {
            std::string handle = (call.args.size() > 0 && call.args[0]) ? GenExpr(*call.args[0]) : "0";
            std::string volume = (call.args.size() > 1 && call.args[1]) ? GenExpr(*call.args[1]) : "1.0";
            EmitLine("QBX::Audio::SetVolume(static_cast<int64_t>(" + handle + "), static_cast<float>(" + volume + "));");
            return;
        }
        case BuiltinId::SndBal: {
            std::string handle = (call.args.size() > 0 && call.args[0]) ? GenExpr(*call.args[0]) : "0";
            std::string x = (call.args.size() > 1 && call.args[1]) ? GenExpr(*call.args[1]) : "0.0f";
            std::string y = (call.args.size() > 2 && call.args[2]) ? GenExpr(*call.args[2]) : "0.0f";
            std::string z = (call.args.size() > 3 && call.args[3]) ? GenExpr(*call.args[3]) : "0.0f";
            std::string channel = (call.args.size() > 4 && call.args[4]) ? GenExpr(*call.args[4]) : "0";
            EmitLine("QBX::Audio::SetBalance(static_cast<int64_t>(" + handle + "), static_cast<float>(" + x + "), static_cast<float>(" + y +
                     "), static_cast<float>(" + z + "), static_cast<int32_t>(" + channel + "));");
            return;
        }
        case BuiltinId::SndPlayCopy: {
            std::string handle = (call.args.size() > 0 && call.args[0]) ? GenExpr(*call.args[0]) : "0";
            std::string volume = (call.args.size() > 1 && call.args[1]) ? GenExpr(*call.args[1]) : "-1.0f";
            std::string x = (call.args.size() > 2 && call.args[2]) ? GenExpr(*call.args[2]) : "0.0f";
            std::string y = (call.args.size() > 3 && call.args[3]) ? GenExpr(*call.args[3]) : "0.0f";
            std::string z = (call.args.size() > 4 && call.args[4]) ? GenExpr(*call.args[4]) : "0.0f";
            EmitLine("QBX::Audio::PlayCopy(static_cast<int64_t>(" + handle + "), static_cast<float>(" + volume + "), static_cast<float>(" + x +
                     "), static_cast<float>(" + y + "), static_cast<float>(" + z + "));");
            return;
        }
        case BuiltinId::SndPlayFile: {
            std::string fileName = (call.args.size() > 0 && call.args[0]) ? GenExpr(*call.args[0]) : "QBX::DString()";
            std::string sync = (call.args.size() > 1 && call.args[1]) ? GenExpr(*call.args[1]) : "0";
            std::string volume = (call.args.size() > 2 && call.args[2]) ? GenExpr(*call.args[2]) : "-1.0f";
            EmitLine("QBX::Audio::PlayFile(" + fileName + ", static_cast<int32_t>(" + sync + "), static_cast<float>(" + volume + "));");
            return;
        }
        case BuiltinId::SndRaw: {
            std::string left = (call.args.size() > 0 && call.args[0]) ? GenExpr(*call.args[0]) : "0.0f";
            std::string right = (call.args.size() > 1 && call.args[1]) ? GenExpr(*call.args[1]) : left;
            std::string handle = (call.args.size() > 2 && call.args[2]) ? GenExpr(*call.args[2]) : "0";
            EmitLine("QBX::Audio::Raw(static_cast<float>(" + left + "), static_cast<float>(" + right + "), static_cast<int64_t>(" + handle + "));");
            return;
        }
        case BuiltinId::SndRawBatch: {
            std::string data = (call.args.size() > 0 && call.args[0]) ? GenExpr(*call.args[0]) : "nullptr";
            std::string channels = (call.args.size() > 1 && call.args[1]) ? GenExpr(*call.args[1]) : "1";
            std::string handle = (call.args.size() > 2 && call.args[2]) ? GenExpr(*call.args[2]) : "0";
            std::string frameCount = (call.args.size() > 3 && call.args[3]) ? GenExpr(*call.args[3]) : "-1";
            EmitLine("QBX::Audio::RawBatch(static_cast<const void*>(" + data + ".data()), static_cast<int32_t>(" + channels + "), static_cast<int64_t>(" +
                     handle + "), static_cast<int64_t>(" + frameCount + "));");
            return;
        }
        case BuiltinId::SndRawDone: {
            std::string handle = !call.args.empty() && call.args[0] ? GenExpr(*call.args[0]) : "0";
            EmitLine("QBX::Audio::RawDone(static_cast<int64_t>(" + handle + "));");
            return;
        }
        case BuiltinId::MidiSoundBank: {
            std::string bank = (call.args.size() > 0 && call.args[0]) ? GenExpr(*call.args[0]) : "QBX::DString()";
            std::string options = (call.args.size() > 1 && call.args[1]) ? GenExpr(*call.args[1]) : "QBX::DString()";
            EmitLine("QBX::Audio::LoadMidiSoundBank(" + bank + ", " + options + ");");
            return;
        }
        case BuiltinId::SoundWait: {
            EmitLine("QBX::Audio::SetSoundWait(true);");
            return;
        }
        case BuiltinId::SoundResume: {
            EmitLine("QBX::Audio::SetSoundWait(false);");
            return;
        }
        case BuiltinId::Sound: {
            std::string frequency = (call.args.size() > 0 && call.args[0]) ? GenExpr(*call.args[0]) : "0.0f";
            std::string duration = (call.args.size() > 1 && call.args[1]) ? GenExpr(*call.args[1]) : "0.0f";
            std::string volume = (call.args.size() > 2 && call.args[2]) ? GenExpr(*call.args[2]) : "-1.0f";
            std::string pan = (call.args.size() > 3 && call.args[3]) ? GenExpr(*call.args[3]) : "std::numeric_limits<float>::quiet_NaN()";
            std::string waveform = (call.args.size() > 4 && call.args[4]) ? GenExpr(*call.args[4]) : "-1";
            std::string waveformParam = (call.args.size() > 5 && call.args[5]) ? GenExpr(*call.args[5]) : "-1.0f";
            std::string voice = (call.args.size() > 6 && call.args[6]) ? GenExpr(*call.args[6]) : "-1";
            EmitLine("QBX::Audio::Sound(static_cast<float>(" + frequency + "), static_cast<float>(" + duration + "), static_cast<float>(" + volume +
                     "), static_cast<float>(" + pan + "), static_cast<int32_t>(" + waveform + "), static_cast<float>(" + waveformParam +
                     "), static_cast<int32_t>(" + voice + "));");
            return;
        }
        case BuiltinId::Play: {
            if (call.args.empty()) {
                EmitLine("QBX::Audio::Play(QBX::DString());");
                return;
            }
            std::string args[4] = {"QBX::DString()", "QBX::DString()", "QBX::DString()", "QBX::DString()"};
            for (size_t i = 0; i < 4 && i < call.args.size(); ++i) {
                if (call.args[i]) {
                    args[i] = GenExpr(*call.args[i]);
                }
            }
            EmitLine("QBX::Audio::Play(" + args[0] + ", " + args[1] + ", " + args[2] + ", " + args[3] + ");");
            return;
        }
        case BuiltinId::Wave: {
            std::string voice = (call.args.size() > 0 && call.args[0]) ? GenExpr(*call.args[0]) : "0";
            std::string block = (call.args.size() > 1 && call.args[1]) ? GenMemBlockForExpr(call.args[1].get(), false) : "QBX::type_mem_block{}";
            std::string frames = (call.args.size() > 2 && call.args[2]) ? GenExpr(*call.args[2]) : "0";
            EmitLine("QBX::Audio::WaveBlock(static_cast<int32_t>(" + voice + "), " + block + ", static_cast<int64_t>(" + frames + "));");
            return;
        }

        // OpenGL and GLU immediate-mode commands and functions.
#define QBC_GL_BUILTIN(id, name, cpp, min, max, ...)                                                                                                           \
    case BuiltinId::id: {                                                                                                                                      \
        EmitLine(GenCastedCall(call, "QBX::Gl::" #cpp, {__VA_ARGS__}));                                                                                        \
    }                                                                                                                                                          \
        return;
#define QBC_GL_FUNCTION(id, name, cpp, typeRef, min, max, ...)                                                                                                 \
    case BuiltinId::id: {                                                                                                                                      \
        EmitLine("static_cast<void>(" + GenCastedCallExpr(call.args, "QBX::Gl::" #cpp, {__VA_ARGS__}) + ");");                                                 \
    }                                                                                                                                                          \
        return;
#include "gl_builtins.inc"
#undef QBC_GL_BUILTIN
#undef QBC_GL_FUNCTION

        default:
            break;
        }

        if (call.kind == TokenKind::KwStop) {
            EmitLine("QBX::System::Stop();");
            return;
        }
        if (call.kind == TokenKind::KwCls) {
            EmitLine("QBX::Console::Cls();");
            return;
        }
        if (call.kind == TokenKind::KwLocate) {
            std::string row = (call.args.size() > 0 && call.args[0]) ? GenExpr(*call.args[0]) : "0";
            std::string col = (call.args.size() > 1 && call.args[1]) ? GenExpr(*call.args[1]) : "0";
            std::string cursor = (call.args.size() > 2 && call.args[2]) ? GenExpr(*call.args[2]) : "-1";
            EmitLine("QBX::Console::Locate(static_cast<int64_t>(" + row + "), static_cast<int64_t>(" + col + "), static_cast<int32_t>(" + cursor + "));");
            return;
        }
        if (call.kind == TokenKind::KwColor) {
            std::string fg = (call.args.size() > 0 && call.args[0]) ? GenExpr(*call.args[0]) : "-1";
            std::string bg = (call.args.size() > 1 && call.args[1]) ? GenExpr(*call.args[1]) : "-1";
            std::string border = (call.args.size() > 2 && call.args[2]) ? GenExpr(*call.args[2]) : "-1";
            EmitLine("QBX::Console::SetColor(static_cast<int32_t>(" + fg + "), static_cast<int32_t>(" + bg + "), static_cast<int32_t>(" + border + "));");
            return;
        }
        if (call.kind == TokenKind::KwWidth) {
            std::string cols = (call.args.size() > 0 && call.args[0]) ? GenExpr(*call.args[0]) : "0";
            std::string rows = (call.args.size() > 1 && call.args[1]) ? GenExpr(*call.args[1]) : "0";
            EmitLine("QBX::Console::Width(static_cast<int64_t>(" + cols + "), static_cast<int64_t>(" + rows + "));");
            return;
        }
        if (call.builtinId == BuiltinId::Dest && !call.args.empty()) {
            std::string arg = GenExpr(*call.args[0]);
            EmitLine("QBX::Graphics::Dest(static_cast<int64_t>(" + arg + "));");
            return;
        }
        if (call.builtinId == BuiltinId::Source && !call.args.empty()) {
            std::string arg = GenExpr(*call.args[0]);
            EmitLine("QBX::Graphics::Source(static_cast<int64_t>(" + arg + "));");
            return;
        }
        if (call.builtinId == BuiltinId::FreeImage) {
            std::string arg = call.args.empty() ? "static_cast<int64_t>(-2147483648LL)" : GenExpr(*call.args[0]);
            EmitLine("QBX::Graphics::FreeImage(static_cast<int64_t>(" + arg + "));");
            return;
        }
        if (call.builtinId == BuiltinId::FreeFont) {
            std::string arg = call.args.empty() ? "static_cast<int64_t>(-1)" : GenExpr(*call.args[0]);
            EmitLine("QBX::Graphics::FreeFont(static_cast<int64_t>(" + arg + "));");
            return;
        }
        if (call.builtinId == BuiltinId::PutImage) {
            std::string source = (!call.args.empty() && call.args[0]) ? ("static_cast<int64_t>(" + GenExpr(*call.args[0]) + ")") : "0LL";
            std::string dest = (call.args.size() > 1 && call.args[1]) ? ("static_cast<int64_t>(" + GenExpr(*call.args[1]) + ")") : "0LL";
            EmitLine("QBX::Graphics::PutImage(" + source + ", " + dest + ", 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0u);");
            return;
        }
        if (call.builtinId == BuiltinId::Font && !call.args.empty()) {
            std::string arg = GenExpr(*call.args[0]);
            std::string arg2 = call.args.size() > 1 ? GenExpr(*call.args[1]) : "static_cast<int64_t>(-2147483648LL)";
            EmitLine("QBX::Graphics::SetFont(static_cast<int64_t>(" + arg + "), static_cast<int64_t>(" + arg2 + "));");
            return;
        }
        if (call.builtinId == BuiltinId::PrintMode && !call.args.empty()) {
            std::string mode = GenExpr(*call.args[0]);
            std::string image = call.args.size() > 1 ? GenExpr(*call.args[1]) : "static_cast<int64_t>(-2147483648LL)";
            EmitLine("QBX::Graphics::SetPrintMode(static_cast<int64_t>(" + mode + "), static_cast<int64_t>(" + image + "));");
            return;
        }
        if (call.builtinId == BuiltinId::PrintString && call.args.size() >= 3) {
            std::string x = GenExpr(*call.args[0]);
            std::string y = GenExpr(*call.args[1]);
            std::string text = GenExpr(*call.args[2]);
            std::string image = (call.args.size() > 3 && call.args[3]) ? GenExpr(*call.args[3]) : "static_cast<int64_t>(-1)";
            EmitLine("QBX::Graphics::PrintStringAt(static_cast<int64_t>(" + x + "), static_cast<int64_t>(" + y + "), " + text +
                     ".Data(), static_cast<int64_t>(" + image + "));");
            return;
        }
        if (call.builtinId == BuiltinId::UPrintString && call.args.size() >= 3) {
            std::string x = GenExpr(*call.args[0]);
            std::string y = GenExpr(*call.args[1]);
            std::string text = GenExpr(*call.args[2]);
            std::string encoding = (call.args.size() > 4 && call.args[4]) ? GenExpr(*call.args[4]) : "0";
            std::string font = (call.args.size() > 5 && call.args[5]) ? GenExpr(*call.args[5]) : "static_cast<int64_t>(-1)";
            std::string image = (call.args.size() > 6 && call.args[6]) ? GenExpr(*call.args[6]) : "static_cast<int64_t>(-1)";
            EmitLine("QBX::Graphics::UPrintStringAt(static_cast<int64_t>(" + x + "), static_cast<int64_t>(" + y + "), " + text +
                     ".Data(), static_cast<int32_t>(" + encoding + "), static_cast<int64_t>(" + font + "), static_cast<int64_t>(" + image + "));");
            return;
        }
        if (call.builtinId == BuiltinId::ScreenShow) {
            EmitLine("QBX::Graphics::ShowWindow();");
            return;
        }
        if (call.builtinId == BuiltinId::ScreenHide) {
            EmitLine("QBX::Graphics::HideWindow();");
            return;
        }
        if (call.builtinId == BuiltinId::ScreenIcon) {
            EmitLine("QBX::Graphics::MinimizeWindow();");
            return;
        }
        if (call.builtinId == BuiltinId::ScreenClick) {
            Emit("QBX::Graphics::ScreenClick(");
            Emit(GenExpr(*call.args[0]));
            Emit(", ");
            Emit(GenExpr(*call.args[1]));
            Emit(", ");
            if (call.args.size() > 2 && call.args[2]) {
                Emit(GenExpr(*call.args[2]));
            } else {
                Emit("std::nullopt");
            }
            EmitLine(");");
            return;
        }
        if (call.builtinId == BuiltinId::MouseHide) {
            std::string mode = (!call.args.empty() && call.args[0]) ? GenExpr(*call.args[0]) : "0";
            EmitLine("QBX::Graphics::MouseHide(" + mode + " != 0);");
            return;
        }
        if (call.builtinId == BuiltinId::MouseCursor && !call.args.empty()) {
            std::string img = GenExpr(*call.args[0]);
            std::string hsX = call.args.size() > 1 && call.args[1] ? GenExpr(*call.args[1]) : "0";
            std::string hsY = call.args.size() > 2 && call.args[2] ? GenExpr(*call.args[2]) : "0";
            EmitLine("QBX::Graphics::MouseCursor(static_cast<int64_t>(" + img + "), static_cast<int32_t>(" + hsX + "), static_cast<int32_t>(" + hsY + "));");
            return;
        }
        if (call.builtinId == BuiltinId::MouseShow) {
            EmitLine("QBX::Graphics::MouseShow();");
            return;
        }
        if (call.builtinId == BuiltinId::MouseMove && call.args.size() >= 2) {
            std::string x = call.args[0] ? GenExpr(*call.args[0]) : "0";
            std::string y = call.args[1] ? GenExpr(*call.args[1]) : "0";
            EmitLine("QBX::Input::MouseMove(static_cast<double>(" + x + "), static_cast<double>(" + y + "));");
            return;
        }
        if (call.builtinId == BuiltinId::WindowSizeLimit && call.args.size() >= 6) {
            std::string hasMin = GenExpr(*call.args[0]);
            std::string minW = GenExpr(*call.args[1]);
            std::string minH = GenExpr(*call.args[2]);
            std::string hasMax = GenExpr(*call.args[3]);
            std::string maxW = GenExpr(*call.args[4]);
            std::string maxH = GenExpr(*call.args[5]);
            EmitLine("QBX::Graphics::WindowSizeLimit(" + hasMin + " != 0, static_cast<int32_t>(" + minW + "), static_cast<int32_t>(" + minH + "), " + hasMax +
                     " != 0, static_cast<int32_t>(" + maxW + "), static_cast<int32_t>(" + maxH + "));");
            return;
        }
        if (call.builtinId == BuiltinId::CapsLock) {
            std::string mode = (!call.args.empty() && call.args[0]) ? "static_cast<int32_t>(" + GenExpr(*call.args[0]) + ")" : "0";
            EmitLine("QBX::Input::SetCapsLock(" + mode + ");");
            return;
        }
        if (call.builtinId == BuiltinId::NumLock) {
            std::string mode = (!call.args.empty() && call.args[0]) ? "static_cast<int32_t>(" + GenExpr(*call.args[0]) + ")" : "0";
            EmitLine("QBX::Input::SetNumLock(" + mode + ");");
            return;
        }
        if (call.builtinId == BuiltinId::ScrollLock) {
            std::string mode = (!call.args.empty() && call.args[0]) ? "static_cast<int32_t>(" + GenExpr(*call.args[0]) + ")" : "0";
            EmitLine("QBX::Input::SetScrollLock(" + mode + ");");
            return;
        }
        if (call.builtinId == BuiltinId::PrintImage) {
            std::string handle = (!call.args.empty() && call.args[0]) ? "static_cast<int64_t>(" + GenExpr(*call.args[0]) + ")" : "0";
            EmitLine("QBX::Graphics::PrintImage(" + handle + ");");
            return;
        }
        if (call.builtinId == BuiltinId::Icon) {
            if (call.args.empty()) {
                EmitLine("QBX::Graphics::SetIcon();");
            } else if (call.args.size() == 1) {
                EmitLine("QBX::Graphics::SetIcon(static_cast<int64_t>(" + GenExpr(*call.args[0]) + "));");
            } else {
                EmitLine("QBX::Graphics::SetIcon(static_cast<int64_t>(" + GenExpr(*call.args[0]) + "), static_cast<int64_t>(" + GenExpr(*call.args[1]) + "));");
            }
            return;
        }
        if (call.builtinId == BuiltinId::KeyClear) {
            std::string buffer = (!call.args.empty() && call.args[0]) ? "static_cast<int32_t>(" + GenExpr(*call.args[0]) + ")" : "0";
            EmitLine("QBX::Input::KeyClear(" + buffer + ");");
            return;
        }
        if (call.builtinId == BuiltinId::LogTrace && !call.args.empty()) {
            EmitLine("QBX::Log::Trace(" + GenExpr(*call.args[0]) + ");");
            return;
        }
        if (call.builtinId == BuiltinId::LogInfo && !call.args.empty()) {
            EmitLine("QBX::Log::Info(" + GenExpr(*call.args[0]) + ");");
            return;
        }
        if (call.builtinId == BuiltinId::LogWarn && !call.args.empty()) {
            EmitLine("QBX::Log::Warn(" + GenExpr(*call.args[0]) + ");");
            return;
        }
        if (call.builtinId == BuiltinId::LogError && !call.args.empty()) {
            EmitLine("QBX::Log::Error(" + GenExpr(*call.args[0]) + ");");
            return;
        }
        if (call.builtinId == BuiltinId::LogMinLevel && !call.args.empty()) {
            EmitLine("QBX::Log::SetMinLevel(static_cast<int32_t>(" + GenExpr(*call.args[0]) + "));");
            return;
        }
        if (call.builtinId == BuiltinId::MapUnicode && call.args.size() >= 2) {
            EmitLine("QBX::Graphics::MapUnicode(static_cast<int64_t>(" + GenExpr(*call.args[0]) + "), static_cast<int64_t>(" + GenExpr(*call.args[1]) + "));");
            return;
        }
        if (call.builtinId == BuiltinId::WriteFile && call.args.size() == 2) {
            EmitLine("QBX::FileSystem::WriteFile(" + GenExpr(*call.args[0]) + ".Data(), " + GenExpr(*call.args[1]) + ");");
            return;
        }

        if (call.builtinId == BuiltinId::Title && !call.args.empty()) {
            EmitLine("QBX::Graphics::SetTitle(" + GenExpr(*call.args[0]) + ");");
            return;
        }
        if (call.builtinId == BuiltinId::PaletteColor && call.args.size() >= 2) {
            const std::string attribute = GenExpr(*call.args[0]);
            const std::string newColor = GenExpr(*call.args[1]);
            const std::string handle = call.args.size() > 2 ? GenExpr(*call.args[2]) : "-1";
            EmitLine("QBX::Graphics::PaletteColor(static_cast<int32_t>(" + attribute + "), static_cast<uint32_t>(" + newColor + "), static_cast<int64_t>(" +
                     handle + "));");
            return;
        }
        if (call.builtinId == BuiltinId::CopyPalette && call.args.size() >= 2) {
            const std::string source = GenExpr(*call.args[0]);
            const std::string dest = GenExpr(*call.args[1]);
            EmitLine("QBX::Graphics::CopyPalette(static_cast<int64_t>(" + source + "), static_cast<int64_t>(" + dest + "));");
            return;
        }
        if (call.builtinId == BuiltinId::ClearColor) {
            const auto isNone = [&](const ExprPtr &expr) -> bool {
                if (!expr) {
                    return true;
                }
                const auto *var = dynamic_cast<const VariableExpr *>(expr.get());
                return var && var->builtinId == BuiltinId::NoneValue;
            };
            const std::string colorExpr =
                call.args.empty() || isNone(call.args[0]) ? "std::nullopt" : "std::optional<uint32_t>(static_cast<uint32_t>(" + GenExpr(*call.args[0]) + "))";
            const std::string handle = call.args.size() > 1 ? GenExpr(*call.args[1]) : "-1";
            EmitLine("QBX::Graphics::ClearColor(" + colorExpr + ", static_cast<int64_t>(" + handle + "));");
            return;
        }
        if (call.builtinId == BuiltinId::Limit) {
            std::string fps = call.args.size() > 0 && call.args[0] ? GenExpr(*call.args[0]) : "0.0";
            EmitLine("QBX::Clock::Limit(static_cast<double>(" + fps + "));");
            EmitLine("QBX::Timer::EventTick = 2000;");
            return;
        }
        if (call.builtinId == BuiltinId::ControlChr) {
            std::string off = "false";
            if (!call.args.empty() && call.args[0]) {
                off = "static_cast<bool>(" + GenExpr(*call.args[0]) + ")";
            }
            EmitLine("QBX::Console::SetControlChr(" + off + ");");
            return;
        }
        if (call.builtinId == BuiltinId::ConsoleCursor) {
            std::string visible = "static_cast<int32_t>(-1)";
            std::string size = "static_cast<int32_t>(-1)";
            if (!call.args.empty() && call.args[0]) {
                visible = "static_cast<int32_t>(" + GenExpr(*call.args[0]) + ")";
            }
            if (call.args.size() > 1 && call.args[1]) {
                size = "static_cast<int32_t>(" + GenExpr(*call.args[1]) + ")";
            }
            EmitLine("QBX::Console::ConsoleCursor(" + visible + ", " + size + ");");
            return;
        }
        if (call.builtinId == BuiltinId::ConsoleFont) {
            std::string name = (!call.args.empty() && call.args[0]) ? GenExpr(*call.args[0]) : "QBX::DString()";
            std::string size = (call.args.size() > 1 && call.args[1]) ? "static_cast<int32_t>(" + GenExpr(*call.args[1]) + ")" : "0";
            EmitLine("QBX::Console::ConsoleFont(" + name + ".Data(), " + size + ");");
            return;
        }
        if (call.builtinId == BuiltinId::ConsoleTitle) {
            std::string title = (!call.args.empty() && call.args[0]) ? GenExpr(*call.args[0]) : "QBX::DString()";
            EmitLine("QBX::Console::ConsoleTitle(" + title + ".Data());");
            return;
        }
        if (call.builtinId == BuiltinId::Console) {
            std::string enabled = "true";
            if (!call.args.empty() && call.args[0]) {
                enabled = "static_cast<bool>(" + GenExpr(*call.args[0]) + ")";
            }
            EmitLine("QBX::Console::SetVisible(" + enabled + ");");
            return;
        }
        if (call.kind == TokenKind::KwChdir && !call.args.empty()) {
            EmitLine("QBX::FileSystem::ChangeDirectory(" + GenExpr(*call.args[0]) + ".Data());");
            return;
        }
        if (call.kind == TokenKind::KwMkdir && !call.args.empty()) {
            EmitLine("QBX::FileSystem::CreateDirectory(" + GenExpr(*call.args[0]) + ".Data());");
            return;
        }
        if (call.kind == TokenKind::KwRmdir && !call.args.empty()) {
            EmitLine("QBX::FileSystem::RemoveDirectory(" + GenExpr(*call.args[0]) + ".Data());");
            return;
        }
        if (call.builtinId == BuiltinId::Name && call.args.size() >= 2) {
            EmitLine("QBX::FileSystem::Rename(" + GenExpr(*call.args[0]) + ".Data(), " + GenExpr(*call.args[1]) + ".Data());");
            return;
        }
        if (call.kind == TokenKind::KwKill && !call.args.empty()) {
            std::string pathExpr = GenExpr(*call.args[0]);
            EmitLine("QBX::FileSystem::Delete(" + pathExpr + ".Data());");
            return;
        }
        if (call.builtinId == BuiltinId::ShellHide) {
            std::string commandExpr = GenExpr(*call.args[0]);
            EmitLine("QBX::Shell::Run(" + commandExpr + ".Data(), true, true);");
            return;
        }

        if (call.builtinId == BuiltinId::Shell) {
            bool wait = (call.flags & 0x01) == 0; // _DONTWAIT clears the wait flag.
            bool hide = (call.flags & 0x02) != 0; // _HIDE sets the hide flag.
            if (call.args.empty()) {
                EmitLine("QBX::Shell::Open(" + std::string(hide ? "true" : "false") + ", " + std::string(wait ? "true" : "false") + ");");
            } else {
                std::string commandExpr = GenExpr(*call.args[0]);
                EmitLine("QBX::Shell::Run(" + commandExpr + ".Data(), " + std::string(hide ? "true" : "false") + ", " + std::string(wait ? "true" : "false") +
                         ");");
            }
            return;
        }

        if (call.builtinId == BuiltinId::Randomize) {
            if (call.args.empty()) {
                EmitLine("QBX::Random::Randomize();");
            } else if (call.flags & 0x01) {
                EmitLine("QBX::Random::RandomizeUsing(static_cast<double>(" + GenExpr(*call.args[0]) + "));");
            } else {
                EmitLine("QBX::Random::Randomize(static_cast<double>(" + GenExpr(*call.args[0]) + "));");
            }
            return;
        }

        if (call.builtinId == BuiltinId::Dest) {
            if (!call.args.empty()) {
                EmitLine("QBX::Graphics::Dest(static_cast<int64_t>(" + GenExpr(*call.args[0]) + "));");
            }
            return;
        }
        if (call.builtinId == BuiltinId::Source) {
            if (!call.args.empty()) {
                EmitLine("QBX::Graphics::Source(static_cast<int64_t>(" + GenExpr(*call.args[0]) + "));");
            }
            return;
        }
        if (call.builtinId == BuiltinId::FreeTimer) {
            EmitLine("QBX::Timer::AllocateTimer();");
            return;
        }
        if (call.builtinId == BuiltinId::SaveImage) {
            std::string filename = GenExpr(*call.args[0]);
            std::string handle = call.args.size() > 1 && call.args[1] ? GenExpr(*call.args[1]) : "static_cast<int64_t>(-2147483648LL)";
            std::string requirements = call.args.size() > 2 && call.args[2] ? GenExpr(*call.args[2]) : "QBX::DString()";
            EmitLine("QBX::Graphics::SaveImage(" + filename + ", " + handle + ", " + requirements + ");");
            return;
        }
        if (call.builtinId == BuiltinId::FreeImage) {
            if (!call.args.empty()) {
                EmitLine("QBX::Graphics::FreeImage(static_cast<int64_t>(" + GenExpr(*call.args[0]) + "));");
            }
            return;
        }
        if (call.builtinId == BuiltinId::Screen) {
            auto screenOpt = [&](std::size_t idx) -> std::string {
                if (call.args.size() > idx && call.args[idx]) {
                    return "std::optional<int32_t>(static_cast<int32_t>(" + GenExpr(*call.args[idx]) + "))";
                }
                return "std::nullopt";
            };
            std::string mode = screenOpt(0);
            std::string active = screenOpt(2);
            std::string visual = screenOpt(3);
            EmitLine("QBX::Graphics::Screen(" + mode + ", " + active + ", " + visual + ");");
            return;
        }
        if (call.kind == TokenKind::KwPcopy && call.args.size() >= 2) {
            std::string src = GenExpr(*call.args[0]);
            std::string dst = GenExpr(*call.args[1]);
            EmitLine("QBX::Graphics::PCopy(static_cast<int64_t>(" + src + "), static_cast<int64_t>(" + dst + "));");
            return;
        }
        if (call.kind == TokenKind::KwEnviron && !call.args.empty()) {
            EmitLine("QBX::System::SetEnv(" + GenExpr(*call.args[0]) + ".Data());");
            return;
        }

        // _MEMFREE m — release memory allocated by _MEMNEW and zero/mark descriptor freed.
        if (call.builtinId == BuiltinId::MemFree && !call.args.empty()) {
            const bool checking = IsCheckingAt(call.location);
            EmitLine("QBX::Memory::Free(" + GenExpr(*call.args[0]) + ", " + (checking ? "true" : "false") + ");");
            return;
        }

        // _MEMCOPY src, srcOffset, size TO dst, dstOffset
        if (call.builtinId == BuiltinId::MemCopy && call.args.size() >= 5) {
            const bool checking = IsCheckingAt(call.location);
            const std::string srcOffset = call.args[1] ? GenExpr(*call.args[1]) : "0";
            const std::string copySize = call.args[2] ? GenExpr(*call.args[2]) : "0";
            const std::string dstOffset = call.args[4] ? GenExpr(*call.args[4]) : "0";
            if (checking) {
                const std::string srcBlock = call.args[0] ? GenExpr(*call.args[0]) : "QBX::type_mem_block{}";
                const std::string dstBlock = call.args[3] ? GenExpr(*call.args[3]) : "QBX::type_mem_block{}";
                EmitLine("QBX::Memory::CopyChecked(" + srcBlock + ", static_cast<intptr_t>(" + srcOffset + "), static_cast<int64_t>(" + copySize + "), " +
                         dstBlock + ", static_cast<intptr_t>(" + dstOffset + "));");
            } else {
                EmitLine("QBX::Memory::Copy(static_cast<intptr_t>(" + srcOffset + "), static_cast<int64_t>(" + copySize + "), static_cast<intptr_t>(" +
                         dstOffset + "));");
            }
            return;
        }

        // _MEMGET m, offset, dest — copy sizeof(dest) bytes from abs address offset into dest
        if (call.builtinId == BuiltinId::MemGet && call.args.size() >= 3 && call.args[2]) {
            const bool checking = IsCheckingAt(call.location);
            const std::string memExpr = call.args[0] ? GenExpr(*call.args[0]) : "QBX::type_mem_block{}";
            const std::string offsetExpr = call.args[1] ? GenExpr(*call.args[1]) : "0";
            const Expr *dest = call.args[2].get();
            const std::string destExpr = GenExpr(*dest);
            if (dest->type && dest->type->kind == TypeRef::Kind::FixedString) {
                if (checking) {
                    EmitLine("QBX::Memory::GetChecked(" + memExpr + ", static_cast<intptr_t>(" + offsetExpr + "), " + destExpr + ");");
                } else {
                    const int64_t fixedLen = dest->type->fixedLength > 0 ? dest->type->fixedLength : 1;
                    EmitLine(destExpr + " = std::string_view(reinterpret_cast<const char*>(static_cast<uintptr_t>(static_cast<intptr_t>(" + offsetExpr +
                             "))), static_cast<std::size_t>(" + std::to_string(fixedLen) + "));");
                }
            } else if (dest->type && dest->type->IsString()) {
                if (checking) {
                    EmitLine("QBX::Memory::GetChecked(" + memExpr + ", static_cast<intptr_t>(" + offsetExpr + "), " + destExpr + ");");
                } else {
                    EmitLine(destExpr + " = QBX::DString(reinterpret_cast<const char*>(static_cast<uintptr_t>(static_cast<intptr_t>(" + offsetExpr + "))), " +
                             destExpr + ".Length());");
                }
            } else if (dest->type && dest->type->IsArray() && dest->type->elementType) {
                const std::string fn = checking ? ("QBX::Memory::GetChecked(" + memExpr + ", ") : "QBX::Memory::Get(";
                if (dest->type->dynamicArray) {
                    const std::string elemType = dest->type->elementType->CppTypeName();
                    EmitLine(fn + "static_cast<intptr_t>(" + offsetExpr + "), " + destExpr + ".data(), static_cast<int64_t>(" + destExpr + ".size() * sizeof(" +
                             elemType + ")));");
                } else if (IsFixedArrayDataContiguous(*dest->type)) {
                    EmitLine(fn + "static_cast<intptr_t>(" + offsetExpr + "), " + FixedArrayDataPtrExpr(*dest->type, destExpr) + ", " +
                             BasicTypeSizeExpr(*dest->type) + ");");
                } else {
                    EmitLine(fn + "static_cast<intptr_t>(" + offsetExpr + "), &(" + destExpr + "), sizeof(" + destExpr + "));");
                }
            } else {
                const std::string destType = dest->type ? dest->type->CppTypeName() : "int32_t";
                if (checking) {
                    EmitLine("QBX::Memory::GetChecked(" + memExpr + ", static_cast<intptr_t>(" + offsetExpr + "), &(" + destExpr + "), sizeof(" + destType +
                             "));");
                } else {
                    EmitLine("QBX::Memory::Get(static_cast<intptr_t>(" + offsetExpr + "), &(" + destExpr + "), sizeof(" + destType + "));");
                }
            }
            return;
        }

        if (call.builtinId == BuiltinId::Bload && call.args.size() >= 1) {
            std::string filename = GenExpr(*call.args[0]);
            std::string ptrExpr = "nullptr";
            std::string sizeExpr = "0";

            if (call.args.size() > 1 && call.args[1]) {
                if (IsArrayReference(*call.args[1])) {
                    GenGetPutArrayArg(*call.args[1], true, ptrExpr, sizeExpr);
                } else {
                    ptrExpr = "reinterpret_cast<void*>(static_cast<uintptr_t>(" + GenExpr(*call.args[1]) + "))";
                    sizeExpr = "-1"; // Unused in offset mode
                }
            }

            EmitLine("QBX::FileSystem::Bload(" + filename + ".Data(), " + ptrExpr + ", " + sizeExpr + ");");
            return;
        }
        if (call.builtinId == BuiltinId::Bsave && call.args.size() >= 2) {
            std::string filename = GenExpr(*call.args[0]);
            std::string ptrExpr = "nullptr";
            std::string sizeExpr = "0";

            if (IsArrayReference(*call.args[1])) {
                GenGetPutArrayArg(*call.args[1], false, ptrExpr, sizeExpr);
                if (call.args.size() > 2 && call.args[2]) {
                    sizeExpr = GenExpr(*call.args[2]); // explicit size override
                }
            } else {
                ptrExpr = "reinterpret_cast<const void*>(static_cast<uintptr_t>(" + GenExpr(*call.args[1]) + "))";
                if (call.args.size() > 2 && call.args[2]) {
                    sizeExpr = GenExpr(*call.args[2]);
                } else {
                    sizeExpr = "-1";
                }
            }

            EmitLine("QBX::FileSystem::Bsave(" + filename + ".Data(), " + ptrExpr + ", " + sizeExpr + ");");
            return;
        }

        // _MEMPUT m, offset, src — copy sizeof(src) bytes from src to abs address offset
        if (call.builtinId == BuiltinId::MemPut && call.args.size() >= 3 && call.args[2]) {
            const bool checking = IsCheckingAt(call.location);
            const std::string memExpr = call.args[0] ? GenExpr(*call.args[0]) : "QBX::type_mem_block{}";
            const std::string offsetExpr = call.args[1] ? GenExpr(*call.args[1]) : "0";
            const std::string fn = checking ? ("QBX::Memory::PutChecked(" + memExpr + ", ") : "QBX::Memory::Put(";
            const Expr *src = call.args[2].get();
            const std::string srcExpr = GenExpr(*src);
            if (src->type && src->type->IsArray() && src->type->elementType) {
                if (src->type->dynamicArray) {
                    const std::string elemType = src->type->elementType->CppTypeName();
                    EmitLine(fn + "static_cast<intptr_t>(" + offsetExpr + "), " + srcExpr + ".data(), static_cast<int64_t>(" + srcExpr + ".size() * sizeof(" +
                             elemType + ")));");
                } else if (IsFixedArrayDataContiguous(*src->type)) {
                    EmitLine(fn + "static_cast<intptr_t>(" + offsetExpr + "), " + FixedArrayDataPtrExpr(*src->type, srcExpr) + ", " +
                             BasicTypeSizeExpr(*src->type) + ");");
                } else {
                    EmitLine(fn + "static_cast<intptr_t>(" + offsetExpr + "), &(" + srcExpr + "), sizeof(" + srcExpr + "));");
                }
            } else if (src->type && src->type->IsString() && src->type->kind != TypeRef::Kind::FixedString) {
                EmitLine(fn + "static_cast<intptr_t>(" + offsetExpr + "), " + srcExpr + ".Data(), " + srcExpr + ".Length());");
            } else if (src->type && src->type->kind == TypeRef::Kind::FixedString) {
                EmitLine(fn + "static_cast<intptr_t>(" + offsetExpr + "), " + srcExpr + ".Data(), sizeof(" + srcExpr + "));");
            } else {
                EmitLine(fn + "static_cast<intptr_t>(" + offsetExpr + "), " + srcExpr + ");");
            }
            return;
        }

        // _MEMFILL m, offset, size, val — fill size bytes at offset with repeating pattern of val
        if (call.builtinId == BuiltinId::MemFill && call.args.size() >= 4 && call.args[3]) {
            const bool checking = IsCheckingAt(call.location);
            const std::string memExpr = call.args[0] ? GenExpr(*call.args[0]) : "QBX::type_mem_block{}";
            const std::string offsetExpr = call.args[1] ? GenExpr(*call.args[1]) : "0";
            const std::string sizeExpr = call.args[2] ? GenExpr(*call.args[2]) : "0";
            const std::string fn = checking ? ("QBX::Memory::FillChecked(" + memExpr + ", ") : "QBX::Memory::Fill(";
            const Expr *val = call.args[3].get();
            const std::string valExpr = GenExpr(*val);
            if (val->type && val->type->IsArray() && val->type->elementType) {
                if (val->type->dynamicArray) {
                    const std::string elemType = val->type->elementType->CppTypeName();
                    EmitLine(fn + "static_cast<intptr_t>(" + offsetExpr + "), static_cast<int64_t>(" + sizeExpr + "), " + valExpr +
                             ".data(), static_cast<int64_t>(" + valExpr + ".size() * sizeof(" + elemType + ")));");
                } else {
                    EmitLine(fn + "static_cast<intptr_t>(" + offsetExpr + "), static_cast<int64_t>(" + sizeExpr + "), &(" + valExpr +
                             "), static_cast<int64_t>(sizeof(" + valExpr + ")));");
                }
            } else {
                EmitLine(fn + "static_cast<intptr_t>(" + offsetExpr + "), static_cast<int64_t>(" + sizeExpr + "), " + valExpr + ");");
            }
            return;
        }

        Symbol *procSymbol = symbols.LookupSubOrFunction(call.name, true);
        if (!procSymbol) {
            return;
        }

        // Bare function calls (without the CALL keyword) are rejected by the analyzer.
        // Defensive guard: do not emit a function call statement unless CALL was used.
        if (procSymbol->kind == SymbolKind::Function && !call.isExplicitCall) {
            return;
        }

        std::string callExpr = BuildUserCallExpr(call.name, call.args, procSymbol, call.location);
        if (!callExpr.empty()) {
            EmitLine(callExpr + ";");
        }
    }

    inline void CodeGenerator::GenField(const FieldStmt &stmt) {
        std::string fileExpr = "static_cast<int64_t>(" + GenExpr(*stmt.fileNum) + ")";
        std::string fieldsStr = "{";
        for (std::size_t i = 0; i < stmt.fields.size(); ++i) {
            if (i > 0)
                fieldsStr += ", ";
            fieldsStr += "{static_cast<int64_t>(" + GenExpr(*stmt.fields[i].width) + "), &" + MangleVar(stmt.fields[i].varName, *BuiltinType::String()) + "}";
        }
        fieldsStr += "}";
        EmitLine("QBX::FileIO::Field(" + fileExpr + ", " + fieldsStr + ");");
    }

    inline void CodeGenerator::GenLSet(const LSetStmt &stmt) {
        if (!stmt.target || !stmt.value) {
            return;
        }
        std::string target = GenExpr(*stmt.target);
        std::string val = GenExpr(*stmt.value);
        if (stmt.isRset) {
            EmitLine("QBX::String::RSet(" + target + ", " + val + ");");
        } else {
            EmitLine("QBX::String::LSet(" + target + ", " + val + ");");
        }
    }

    inline void CodeGenerator::GenMid(const MidStmt &stmt) {
        if (!stmt.target || !stmt.start || !stmt.value) {
            return;
        }
        std::string target = GenExpr(*stmt.target);
        std::string start = "static_cast<int64_t>(" + GenExpr(*stmt.start) + ")";
        std::string length = stmt.length ? ("static_cast<int64_t>(" + GenExpr(*stmt.length) + ")") : "-1";
        std::string val = GenExpr(*stmt.value);
        EmitLine("QBX::String::MidStatement(" + target + ", " + start + ", " + length + ", " + val + ");");
    }

    inline void CodeGenerator::GenAsc(const AscStmt &stmt) {
        if (!stmt.target || !stmt.value) {
            return;
        }
        std::string target = GenExpr(*stmt.target);
        std::string pos = stmt.position ? ("static_cast<int64_t>(" + GenExpr(*stmt.position) + ")") : "1";
        std::string val = "static_cast<int64_t>(" + GenExpr(*stmt.value) + ")";
        EmitLine("QBX::String::AscStatement(" + target + ", " + pos + ", " + val + ");");
    }

    inline void CodeGenerator::GenGetPut(const GetPutStmt &gp) {
        if (gp.isGraphics) {
            std::string ptrExpr;
            std::string sizeExpr;
            GenGetPutArrayArg(*gp.array, gp.isGet, ptrExpr, sizeExpr);

            if (gp.isGet) {
                std::string x1 = GenCoordinate(gp.start, true);
                std::string y1 = GenCoordinate(gp.start, false);
                std::string x2 = GenCoordinate(gp.end, true);
                std::string y2 = GenCoordinate(gp.end, false);
                EmitLine("QBX::Graphics::Get(" + x1 + ", " + y1 + ", " + x2 + ", " + y2 + ", " + ptrExpr + ", " + sizeExpr + ");");
                return;
            }

            std::string x = GenCoordinate(gp.start, true);
            std::string y = GenCoordinate(gp.start, false);

            int32_t action = 0; // default XOR
            const std::string upper = QBX::String::ToUpper(gp.action);
            if (upper == Keyword::K_PSET) {
                action = 1;
            } else if (upper == Keyword::K_PRESET) {
                action = 2;
            } else if (upper == Keyword::K_AND) {
                action = 3;
            } else if (upper == Keyword::K_OR) {
                action = 4;
            } else if (upper == Keyword::K_XOR || upper.empty()) {
                action = 0;
            }

            std::string clip = gp.clip ? "true" : "false";
            std::string omitColor = gp.border ? ("std::optional<uint32_t>(static_cast<uint32_t>(" + GenExpr(*gp.border) + "))") : "std::nullopt";

            EmitLine("QBX::Graphics::Put(" + x + ", " + y + ", " + ptrExpr + ", " + sizeExpr + ", " + std::to_string(action) + ", " + clip + ", " + omitColor +
                     ");");
            return;
        }

        if (!gp.fileNum) {
            return;
        }

        std::string fileExpr = "static_cast<int64_t>(" + GenExpr(*gp.fileNum) + ")";
        std::string recExpr = gp.recNum.has_value() && gp.recNum.value() ? "static_cast<int64_t>(" + GenExpr(*gp.recNum.value()) + ")" : "-1";

        if (!gp.variable) {
            if (gp.isGet) {
                EmitLine("QBX::IO::GetField(" + fileExpr + ", " + recExpr + ");");
            } else {
                EmitLine("QBX::IO::PutField(" + fileExpr + ", " + recExpr + ");");
            }
            return;
        }

        std::string varExpr = GenExpr(*gp.variable);
        bool isString = gp.variable->type && gp.variable->type->IsString();

        if (gp.recNum.has_value() && gp.recNum.value()) {
            std::string recExpr = "static_cast<int64_t>(" + GenExpr(*gp.recNum.value()) + ")";
            if (gp.isGet) {
                if (isString) {
                    EmitLine(varExpr + " = QBX::IO::GetString(" + fileExpr + ", " + recExpr + ");");
                } else {
                    std::string typeName = gp.variable->type ? gp.variable->type->CppTypeName() : "int32_t";
                    EmitLine("QBX::IO::GetBytes(" + fileExpr + ", reinterpret_cast<void*>(&(" + varExpr + ")), sizeof(" + typeName + "), " + recExpr + ");");
                }
            } else {
                if (isString) {
                    EmitLine("QBX::IO::PutString(" + fileExpr + ", " + varExpr + ", " + recExpr + ");");
                } else {
                    std::string typeName = gp.variable->type ? gp.variable->type->CppTypeName() : "int32_t";
                    EmitLine("QBX::IO::PutBytes(" + fileExpr + ", reinterpret_cast<const void*>(&(" + varExpr + ")), sizeof(" + typeName + "), " + recExpr +
                             ");");
                }
            }
        } else {
            if (gp.isGet) {
                if (isString) {
                    EmitLine(varExpr + " = QBX::IO::GetString(" + fileExpr + ");");
                } else {
                    std::string typeName = gp.variable->type ? gp.variable->type->CppTypeName() : "int32_t";
                    EmitLine("QBX::IO::GetBytes(" + fileExpr + ", reinterpret_cast<void*>(&(" + varExpr + ")), sizeof(" + typeName + "));");
                }
            } else {
                if (isString) {
                    EmitLine("QBX::IO::PutString(" + fileExpr + ", " + varExpr + ");");
                } else {
                    std::string typeName = gp.variable->type ? gp.variable->type->CppTypeName() : "int32_t";
                    EmitLine("QBX::IO::PutBytes(" + fileExpr + ", reinterpret_cast<const void*>(&(" + varExpr + ")), sizeof(" + typeName + "));");
                }
            }
        }
    }

    inline void CodeGenerator::GenData(const DataStmt &) {
        // DATA items are collected and emitted as a flat buffer at file scope.
    }

    inline void CodeGenerator::GenRead(const ReadStmt &read) {
        for (const auto &target : read.targets) {
            std::string typeName = target->type ? target->type->CppTypeName() : "int32_t";
            EmitLine(GenExpr(*target) + " = QBX::DataStore::Read<" + typeName + ">();");
        }
    }

    inline void CodeGenerator::GenRestore(const RestoreStmt &restore) {
        if (restore.label.has_value()) {
            auto it = dataLabelOffsets.find(*restore.label);
            if (it != dataLabelOffsets.end()) {
                EmitLine("QBX::DataStore::Restore(" + std::to_string(static_cast<intptr_t>(it->second)) + ");");
            } else {
                EmitLine("QBX::DataStore::Restore();");
            }
        } else {
            EmitLine("QBX::DataStore::Restore();");
        }
    }

    inline void CodeGenerator::GenLabel(const LabelStmt &label) {
        // Emit a null statement after the label so it is never the last thing
        // in a compound statement (C++20 labels cannot precede a '}' without an
        // intervening statement; this is allowed in C++23 but we target gnu++20).
        EmitLine(MangleLabel(label.label) + ": ;");
    }

    inline void CodeGenerator::GenGoto(const GotoStmt &gt) {
        if (InEventHandlerThunk()) {
            return;
        }
        if (inErrorHandlerThunk) {
            int64_t handlerId = EnsureErrorHandlerId(gt.label);
            EmitLine("return -" + std::to_string(handlerId) + ";");
            return;
        }
        EmitLine("goto " + MangleLabel(gt.label) + ";");
    }

    inline void CodeGenerator::GenOnGoto(const OnGotoStmt &ogt) {
        if (ogt.isGosub) {
            // ON TIMER(n) GOSUB label sets up an interval-based event handler.
            if (ogt.selector && ogt.selector->NodeKind() == "Call") {
                const auto *call = dynamic_cast<const CallExpr *>(ogt.selector.get());
                if (call && call->builtinId == BuiltinId::Timer && !call->args.empty() && !ogt.targets.empty()) {
                    std::string id = "0";
                    std::string interval;
                    if (call->args.size() >= 2) {
                        id = GenExpr(*call->args[0]);
                        interval = GenExpr(*call->args[1]);
                    } else {
                        interval = GenExpr(*call->args[0]);
                    }
                    EmitLine("QBX::Timer::SetHandlerAddress(static_cast<int64_t>(" + id + "), __qbc_timer_handler_" + MangleLabel(ogt.targets[0]) + ");");
                    EmitLine("QBX::Timer::SetInterval(static_cast<int64_t>(" + id + "), static_cast<double>(" + interval + "));");
                    return;
                }
            }

            std::string selector = GenExpr(*ogt.selector);
            const std::string id = std::to_string(currentStmtId);
            EmitLine("switch (static_cast<int32_t>(std::round(static_cast<double>(" + selector + ")))) {");
            {
                for (size_t i = 0; i < ogt.targets.size(); ++i) {
                    EmitLine("case " + std::to_string(i + 1) + ":");
                    EmitLine("__qbc_gosub_stack.push_back(static_cast<void*>(&&__qbc_gosub_ret_" + id + "));");
                    EmitLine("goto " + MangleLabel(ogt.targets[i]) + ";");
                }
                EmitLine("default: break;");
            }
            EmitLine("}");
            EmitLine("__qbc_gosub_ret_" + id + ": ;");
            return;
        }

        // ON expression GOTO label1, label2, ...
        // Evaluate the expression and switch based on its value
        std::string selector = GenExpr(*ogt.selector);
        EmitLine("switch (static_cast<int32_t>(std::round(static_cast<double>(" + selector + ")))) {");
        {
            for (size_t i = 0; i < ogt.targets.size(); ++i) {
                // Case index is 1-based (first target is case 1, second is case 2, etc.)
                EmitLine("case " + std::to_string(i + 1) + ":");
                EmitLine("goto " + MangleLabel(ogt.targets[i]) + ";");
            }

            // Default: do nothing (fall through)
            EmitLine("default: break;");
        }
        EmitLine("}");
    }

    inline void CodeGenerator::GenTimer(const TimerStmt &timer) {
        std::string idStr = timer.id ? GenExpr(*timer.id) : "0";
        switch (timer.mode) {
        case TimerStmt::Mode::On: {
            EmitLine("QBX::Timer::On(static_cast<int64_t>(" + idStr + "));");
            break;
        }
        case TimerStmt::Mode::Off:
            EmitLine("QBX::Timer::Off(static_cast<int64_t>(" + idStr + "));");
            break;
        case TimerStmt::Mode::Stop:
            EmitLine("QBX::Timer::Stop(static_cast<int64_t>(" + idStr + "));");
            break;
        case TimerStmt::Mode::Free:
            EmitLine("QBX::Timer::FreeTimer(static_cast<int64_t>(" + idStr + "));");
            break;
        }
    }

    inline void CodeGenerator::GenSignal(const SignalStmt &stmt) {
        std::string sigStr = stmt.sig ? GenExpr(*stmt.sig) : "0";
        switch (stmt.mode) {
        case SignalStmt::Mode::On:
            EmitLine("QBX::Signal::On(static_cast<int64_t>(" + sigStr + "));");
            break;
        case SignalStmt::Mode::Off:
            EmitLine("QBX::Signal::Off(static_cast<int64_t>(" + sigStr + "));");
            break;
        case SignalStmt::Mode::Stop:
            EmitLine("QBX::Signal::Stop(static_cast<int64_t>(" + sigStr + "));");
            break;
        }
    }

    inline void CodeGenerator::GenRaiseSignal(const RaiseSignalStmt &stmt) {
        std::string sigStr = stmt.sig ? GenExpr(*stmt.sig) : "0";
        std::string pidStr = stmt.pid ? GenExpr(*stmt.pid) : "0";
        EmitLine("QBX::Signal::Raise(static_cast<int64_t>(" + sigStr + "), static_cast<int64_t>(" + pidStr + "));");
    }

    inline void CodeGenerator::GenUEvent(const UEventStmt &stmt) {
        std::string channelStr = stmt.channel ? GenExpr(*stmt.channel) : "0";
        switch (stmt.mode) {
        case UEventStmt::Mode::On:
            EmitLine("QBX::UEvent::On(static_cast<int64_t>(" + channelStr + "));");
            break;
        case UEventStmt::Mode::Off:
            EmitLine("QBX::UEvent::Off(static_cast<int64_t>(" + channelStr + "));");
            break;
        case UEventStmt::Mode::Stop:
            EmitLine("QBX::UEvent::Stop(static_cast<int64_t>(" + channelStr + "));");
            break;
        }
    }

    inline void CodeGenerator::GenSetUEvent(const SetUEventStmt &stmt) {
        std::string channelStr = stmt.channel ? GenExpr(*stmt.channel) : "1";
        EmitLine("QBX::UEvent::Trigger(static_cast<int64_t>(" + channelStr + "));");
    }

    inline void CodeGenerator::GenGosub(const GosubStmt &gs) {
        const std::string id = std::to_string(currentStmtId);
        EmitLine("__qbc_gosub_stack.push_back(static_cast<void*>(&&__qbc_gosub_ret_" + id + "));");
        EmitLine("goto " + MangleLabel(gs.label) + ";");
        EmitLine("__qbc_gosub_ret_" + id + ": ;");
    }

    inline void CodeGenerator::GenReturn(const ReturnStmt &) {
        if (InEventHandlerThunk()) {
            EmitLine("return 0;");
            return;
        }
        EmitLine("if (__qbc_gosub_stack.empty()) {");
        {
            EmitLine("QBX::Error::Raise(QBX::Error::Code::ReturnWithoutGoSub);");
            EmitLine("QBX::Error::AbortUnhandled();");
        }
        EmitLine("}");
        EmitLine("__qbc_gosub_return = __qbc_gosub_stack.back();");
        EmitLine("__qbc_gosub_stack.pop_back();");
        EmitLine("__qbc_dummy_label_" + std::to_string(currentStmtId) + ":");
        EmitLine("(void)&&__qbc_dummy_label_" + std::to_string(currentStmtId) + ";");
        EmitLine("goto *__qbc_gosub_return;");
    }

    inline void CodeGenerator::GenExit(const ExitStmt &ex) {
        switch (ex.target) {
        case ExitStmt::Target::Sub:
            EmitLine("return;");
            break;
        case ExitStmt::Target::Function:
        case ExitStmt::Target::DefFn:
            if (!functionStack.empty()) {
                const FunctionDefStmt &func = *functionStack.back();
                EmitLine("return " + MangleVar(func.name, func.returnType) + ";");
            } else {
                EmitLine("return;");
            }
            break;
        case ExitStmt::Target::For:
        case ExitStmt::Target::Do:
        case ExitStmt::Target::While:
            EmitLine("break;");
            break;
        case ExitStmt::Target::Select:
            if (!selectLabelStack.empty()) {
                EmitLine("goto " + selectLabelStack.back().endLabel + ";");
            } else {
                sink.Error("EXIT SELECT outside SELECT block", ex.location);
            }
            break;
        case ExitStmt::Target::Case:
            if (!selectLabelStack.empty()) {
                EmitLine("goto " + selectLabelStack.back().nextCaseLabel + ";");
            } else {
                sink.Error("EXIT CASE outside SELECT block", ex.location);
            }
            break;
        }
    }

    inline void CodeGenerator::GenContinue(const ContinueStmt &cont) {
        if (loopDepth <= 0) {
            sink.Error("_CONTINUE must appear inside a loop", cont.location);
            return;
        }
        EmitLine("continue;");
    }

    inline void CodeGenerator::GenEnd(const EndStmt &end) {
        if (end.exitCode.has_value() && end.exitCode.value()) {
            std::string code = GenExpr(*end.exitCode.value());
            EmitLine("QBX::System::End(static_cast<int32_t>(" + code + "));");
        } else {
            EmitLine("QBX::System::End();");
        }
    }

    inline void CodeGenerator::GenSystem(const SystemStmt &sys) {
        if (sys.exitCode.has_value() && sys.exitCode.value()) {
            std::string code = GenExpr(*sys.exitCode.value());
            EmitLine("QBX::System::System(static_cast<int32_t>(" + code + "));");
        } else {
            EmitLine("QBX::System::System();");
        }
    }

    inline void CodeGenerator::GenSwap(const SwapStmt &sw) {
        if (!sw.a || !sw.b) {
            return;
        }
        EmitLine("std::swap(" + GenExpr(*sw.a) + ", " + GenExpr(*sw.b) + ");");
    }

    inline void CodeGenerator::GenErase(const EraseStmt &er) {
        for (const EraseStmt::Item &item : er.arrays) {
            if (item.memberObject) {
                // Deep member ERASE: ERASE obj(i).member1(j).leafMember
                // memberObject is the parent element; item.member is the leaf array field name.
                std::string parentExpr = GenExpr(*item.memberObject);

                // Determine member type from the parent type.
                std::string memberTypeName;
                if (item.memberObject->type) {
                    const TypeRef *parentType = item.memberObject->type.get();
                    // Unwrap array to element type if needed (e.g., MemberExpr returns array elem).
                    if (parentType->IsArray() && parentType->elementType) {
                        parentType = parentType->elementType.get();
                    }
                    if (parentType->IsUserType()) {
                        const UserTypeInfo *udti = types.FindUserType(parentType->userTypeName);
                        if (udti) {
                            if (const UserTypeField *fld = udti->FindField(item.member)) {
                                const TypeRef *fldType = fld->type.get();
                                if (fldType) {
                                    memberTypeName = fldType->CppTypeName();
                                }
                            }
                        }
                    }
                }

                // Normalize member name via the type system (case-insensitive),
                // then mangle it to match the mangled struct field name.
                std::string resolvedMember = MangleField(item.member);
                if (item.memberObject->type) {
                    const TypeRef *parentType = item.memberObject->type.get();
                    if (parentType->IsArray() && parentType->elementType) {
                        parentType = parentType->elementType.get();
                    }
                    if (parentType->IsUserType()) {
                        const UserTypeInfo *udti = types.FindUserType(parentType->userTypeName);
                        if (udti) {
                            if (const UserTypeField *fld = udti->FindField(item.member)) {
                                resolvedMember = MangleField(fld->name);
                            }
                        }
                    }
                }

                if (memberTypeName.empty()) {
                    memberTypeName = "std::decay_t<decltype(" + parentExpr + "." + resolvedMember + ")>";
                }
                EmitLine(parentExpr + "." + resolvedMember + " = " + memberTypeName + "{};");
                continue;
            }

            if (!item.member.empty()) {
                // Member array erase: ERASE obj.MEMBER or ERASE obj(idx).MEMBER
                Symbol *symbol = symbols.Lookup(item.name);
                if (!symbol) {
                    continue;
                }
                const TypeRef &arrType = symbol->type ? *symbol->type : *BuiltinType::Single();
                std::string varName = MangleVar(symbol->name, arrType);
                if (!symbol->commonBlock.empty()) {
                    varName = "COMMON_" + QBX::String::ToUpperIdentifier(symbol->commonBlock) + "::" + varName;
                }

                // Look up the field type to determine the correct zero initializer.
                // Mangle the field name to match the emitted struct member name.
                std::string memberTypeName;
                std::string mangledMember = MangleField(item.member);
                const TypeRef *elemType = arrType.IsArray() && arrType.elementType ? arrType.elementType.get() : &arrType;
                if (elemType->IsUserType()) {
                    const UserTypeInfo *udti = types.FindUserType(elemType->userTypeName);
                    if (udti) {
                        if (const UserTypeField *fld = udti->FindField(item.member)) {
                            const TypeRef *fldType = fld->type.get();
                            if (fldType) {
                                memberTypeName = fldType->CppTypeName();
                            }
                            mangledMember = MangleField(fld->name);
                        }
                    }
                }
                if (memberTypeName.empty()) {
                    memberTypeName = "std::decay_t<decltype(" + varName + "." + mangledMember + ")>";
                }

                if (item.index && arrType.IsArray()) {
                    // Indexed: ERASE obj(idx).MEMBER — only erase that element's member.
                    int64_t lower = 0;
                    if (!arrType.dimensions.empty()) {
                        lower = arrType.dimensions[0].lower;
                    }
                    std::string idxExpr = GenExpr(*item.index);
                    std::string accessExpr = varName + "[" + idxExpr;
                    if (lower != 0) {
                        accessExpr += " - " + std::to_string(lower);
                    }
                    accessExpr += "]";
                    EmitLine(accessExpr + "." + mangledMember + " = " + memberTypeName + "{};");
                } else if (arrType.IsArray()) {
                    // No index: erase member across all elements.
                    EmitLine("for (auto &__erase_elem : " + varName + ") { __erase_elem." + mangledMember + " = " + memberTypeName + "{}; }");
                } else {
                    // Scalar UDT: fill the member array.
                    EmitLine(varName + "." + mangledMember + " = " + memberTypeName + "{};");
                }
                continue;
            }

            // Plain array erase: ERASE arrayName
            Symbol *symbol = symbols.Lookup(item.name, SymbolKind::Array);
            if (!symbol) {
                continue;
            }

            const TypeRef &arrayType = symbol->type ? *symbol->type : *BuiltinType::Single();
            std::string varName = MangleVar(symbol->name, arrayType);
            if (!symbol->commonBlock.empty()) {
                varName = "COMMON_" + QBX::String::ToUpperIdentifier(symbol->commonBlock) + "::" + varName;
            }
            if (symbol->isDynamic || (arrayType.IsArray() && arrayType.dynamicArray)) {
                // Dynamic (REDIM) array or open-array parameter: ERASE deallocates/zeroes it.
                EmitLine(varName + ".Clear();");
            } else {
                // Static (DIM) array: ERASE reinitializes to zero/default.
                EmitLine(varName + " = " + arrayType.CppTypeName() + "{};");
            }
        }
    }

    inline void CodeGenerator::GenLine(const LineStmt &line) {
        std::string x1 = line.startOmitted ? "QBX::Graphics::GetCursorX()" : GenCoordinate(line.start, true);
        std::string y1 = line.startOmitted ? "QBX::Graphics::GetCursorY()" : GenCoordinate(line.start, false);
        std::string x2 = GenCoordinate(line.end, true);
        std::string y2 = GenCoordinate(line.end, false);
        std::string color = line.color ? ("std::optional<uint32_t>(static_cast<uint32_t>(" + GenExpr(*line.color) + "))") : "std::nullopt";
        int32_t flags = 0;
        if (line.style == LineStmt::Style::Box) {
            flags = 1;
        } else if (line.style == LineStmt::Style::BoxFilled) {
            flags = 2;
        }
        std::string style = line.styleExpr ? "1" : "0";
        std::string pattern = line.styleExpr ? ("static_cast<uint32_t>(static_cast<uint16_t>(" + GenExpr(*line.styleExpr) + "))") : "0xFFFFu";
        EmitLine("QBX::Graphics::Line(" + x1 + ", " + y1 + ", " + x2 + ", " + y2 + ", " + color + ", " + style + ", " + pattern + ", " + std::to_string(flags) +
                 ");");
    }

    inline void CodeGenerator::GenCircle(const CircleStmt &circle) {
        std::string x = GenCoordinate(circle.center, true);
        std::string y = GenCoordinate(circle.center, false);
        std::string r = circle.radius ? ("static_cast<double>(" + GenExpr(*circle.radius) + ")") : "0.0";
        std::string color = circle.color ? ("std::optional<uint32_t>(static_cast<uint32_t>(" + GenExpr(*circle.color) + "))") : "std::nullopt";
        std::string start = circle.startAngle ? ("std::optional<double>(" + GenExpr(*circle.startAngle) + ")") : "std::nullopt";
        std::string end = circle.endAngle ? ("std::optional<double>(" + GenExpr(*circle.endAngle) + ")") : "std::nullopt";
        std::string aspect = circle.aspect ? ("std::optional<double>(" + GenExpr(*circle.aspect) + ")") : "std::nullopt";
        EmitLine("QBX::Graphics::Circle(" + x + ", " + y + ", " + r + ", " + color + ", " + start + ", " + end + ", " + aspect + ", 0);");
    }

    inline void CodeGenerator::GenPaint(const PaintStmt &paint) {
        std::string x = GenCoordinate(paint.center, true);
        std::string y = GenCoordinate(paint.center, false);
        std::string border = paint.border ? ("std::optional<uint32_t>(static_cast<uint32_t>(" + GenExpr(*paint.border) + "))") : "std::nullopt";
        if (paint.fill && paint.fill->type && paint.fill->type->IsString()) {
            std::string fill = "(" + GenExpr(*paint.fill) + ")";
            EmitLine("QBX::Graphics::Paint(" + x + ", " + y + ", " + fill + ", " + border + ");");
        } else {
            std::string fill = paint.fill ? ("std::optional<uint32_t>(static_cast<uint32_t>(" + GenExpr(*paint.fill) + "))") : "std::nullopt";
            EmitLine("QBX::Graphics::Paint(" + x + ", " + y + ", " + fill + ", " + border + ");");
        }
    }

    inline void CodeGenerator::GenPalette(const PaletteStmt &palette) {
        if (!palette.isUsing) {
            if (!palette.attribute || !palette.color) {
                EmitLine("QBX::Graphics::ResetPalette(-1);");
                return;
            }
            const std::string attribute = GenExpr(*palette.attribute);
            const std::string color = GenExpr(*palette.color);
            EmitLine("QBX::Graphics::PaletteColor(static_cast<int32_t>(" + attribute + "), static_cast<uint32_t>(" + color + "), -1);");
            return;
        }
        if (!palette.usingArray) {
            return;
        }
        const std::string arrExpr = GenExpr(*palette.usingArray);
        const std::string start = palette.usingStart ? GenExpr(*palette.usingStart) : "0";
        const std::string count = palette.usingCount ? GenExpr(*palette.usingCount) : "-1";
        const TypeRef *arrType = palette.usingArray->type ? palette.usingArray->type.get() : nullptr;
        const bool fixedLower = (arrType && arrType->IsFixedArray() && !arrType->dimensions.empty());
        const std::string lowerExpr =
            fixedLower ? (std::to_string(arrType->dimensions[0].lower) + "LL") : ("static_cast<int64_t>(" + arrExpr + ".LowerBound(0))");
        EmitLine("QBX::Graphics::PaletteUsing(" + arrExpr + ", static_cast<int64_t>(" + start + "), " + lowerExpr + ", static_cast<int64_t>(" + count +
                 "), -1);");
    }

    inline void CodeGenerator::GenPset(const PsetStmt &pset) {
        std::string x = GenCoordinate(pset.point, true);
        std::string y = GenCoordinate(pset.point, false);
        std::string color = pset.color ? ("std::optional<uint32_t>(static_cast<uint32_t>(" + GenExpr(*pset.color) + "))") : "std::nullopt";
        EmitLine("QBX::Graphics::PSet(" + x + ", " + y + ", " + color + ", " + std::string(pset.isPreset ? "true" : "false") + ");");
    }

    inline void CodeGenerator::GenWindow(const WindowStmt &window) {
        if (window.reset) {
            EmitLine("QBX::Graphics::Window();");
            return;
        }
        std::string x1 = GenCoordinate(window.start, true);
        std::string y1 = GenCoordinate(window.start, false);
        std::string x2 = GenCoordinate(window.end, true);
        std::string y2 = GenCoordinate(window.end, false);
        EmitLine("QBX::Graphics::Window(" + std::string(window.screen ? "true" : "false") + ", " + x1 + ", " + y1 + ", " + x2 + ", " + y2 + ");");
    }

    inline void CodeGenerator::GenView(const ViewStmt &view) {
        if (view.reset) {
            EmitLine("QBX::Graphics::View();");
            return;
        }
        std::string x1 = GenCoordinate(view.start, true);
        std::string y1 = GenCoordinate(view.start, false);
        std::string x2 = GenCoordinate(view.end, true);
        std::string y2 = GenCoordinate(view.end, false);
        std::string fill = view.fill ? ("std::optional<uint32_t>(static_cast<uint32_t>(" + GenExpr(*view.fill) + "))") : "std::nullopt";
        std::string border = view.border ? ("std::optional<uint32_t>(static_cast<uint32_t>(" + GenExpr(*view.border) + "))") : "std::nullopt";
        EmitLine("QBX::Graphics::View(" + std::string(view.screen ? "true" : "false") + ", static_cast<int32_t>(" + x1 + "), static_cast<int32_t>(" + y1 +
                 "), static_cast<int32_t>(" + x2 + "), static_cast<int32_t>(" + y2 + "), " + fill + ", " + border + ");");
    }

    inline void CodeGenerator::GenViewPrint(const ViewPrintStmt &viewPrint) {
        if (!viewPrint.topLine || !viewPrint.bottomLine) {
            EmitLine("QBX::Graphics::ViewPrint();");
            return;
        }
        EmitLine("QBX::Graphics::ViewPrint(static_cast<int64_t>(" + GenExpr(**viewPrint.topLine) + "), static_cast<int64_t>(" +
                 GenExpr(**viewPrint.bottomLine) + "));");
    }

    inline void CodeGenerator::GenMapTriangle(const MapTriangleStmt &mt) {
        auto genMapCoord = [this](const ExprPtr &expr, bool step) -> std::string {
            if (!expr) {
                return step ? "QBX::Graphics::GetCursorX()" : "0.0f";
            }
            std::string base = "(" + GenExpr(*expr) + ")";
            if (step) {
                base = "(QBX::Graphics::GetCursorX() + " + base + ")";
            }
            return base;
        };
        auto genMapCoordY = [this](const ExprPtr &expr, bool step) -> std::string {
            if (!expr) {
                return step ? "QBX::Graphics::GetCursorY()" : "0.0f";
            }
            std::string base = "(" + GenExpr(*expr) + ")";
            if (step) {
                base = "(QBX::Graphics::GetCursorY() + " + base + ")";
            }
            return base;
        };

        const bool is3D = mt.dest[0].hasZ;

        uint32_t flags = 0;
        if (mt.seamless) {
            flags |= 1u;
        }
        flags |= (static_cast<uint32_t>(mt.cull) << 1u);
        flags |= (static_cast<uint32_t>(mt.smooth) << 3u);

        std::string source = mt.sourceImage ? ("static_cast<int64_t>(" + GenExpr(*mt.sourceImage) + ")") : "0LL";
        std::string dest = mt.destImage ? ("static_cast<int64_t>(" + GenExpr(*mt.destImage) + ")") : "-1LL";

        auto sx1 = genMapCoord(mt.source[0].x, mt.source[0].step);
        auto sy1 = genMapCoordY(mt.source[0].y, mt.source[0].step);
        auto sx2 = genMapCoord(mt.source[1].x, mt.source[1].step);
        auto sy2 = genMapCoordY(mt.source[1].y, mt.source[1].step);
        auto sx3 = genMapCoord(mt.source[2].x, mt.source[2].step);
        auto sy3 = genMapCoordY(mt.source[2].y, mt.source[2].step);

        auto dx1 = genMapCoord(mt.dest[0].x, mt.dest[0].step);
        auto dy1 = genMapCoordY(mt.dest[0].y, mt.dest[0].step);
        auto dz1 = is3D ? ("static_cast<float>(" + (mt.dest[0].z ? GenExpr(*mt.dest[0].z) : std::string("0.0f")) + ")") : "0.0f";
        auto dx2 = genMapCoord(mt.dest[1].x, mt.dest[1].step);
        auto dy2 = genMapCoordY(mt.dest[1].y, mt.dest[1].step);
        auto dz2 = is3D ? ("static_cast<float>(" + (mt.dest[1].z ? GenExpr(*mt.dest[1].z) : std::string("0.0f")) + ")") : "0.0f";
        auto dx3 = genMapCoord(mt.dest[2].x, mt.dest[2].step);
        auto dy3 = genMapCoordY(mt.dest[2].y, mt.dest[2].step);
        auto dz3 = is3D ? ("static_cast<float>(" + (mt.dest[2].z ? GenExpr(*mt.dest[2].z) : std::string("0.0f")) + ")") : "0.0f";

        EmitLine("QBX::Graphics::MapTriangle(" + source +
                 ", "
                 "static_cast<float>(" +
                 sx1 + "), static_cast<float>(" + sy1 +
                 "), "
                 "static_cast<float>(" +
                 sx2 + "), static_cast<float>(" + sy2 +
                 "), "
                 "static_cast<float>(" +
                 sx3 + "), static_cast<float>(" + sy3 + "), " + dest + ", " + (is3D ? "true" : "false") +
                 ", "
                 "static_cast<float>(" +
                 dx1 + "), static_cast<float>(" + dy1 + "), static_cast<float>(" + dz1 +
                 "), "
                 "static_cast<float>(" +
                 dx2 + "), static_cast<float>(" + dy2 + "), static_cast<float>(" + dz2 +
                 "), "
                 "static_cast<float>(" +
                 dx3 + "), static_cast<float>(" + dy3 + "), static_cast<float>(" + dz3 + "), " + std::to_string(flags) + "u);");
    }

    inline void CodeGenerator::GenDepthBuffer(const DepthBufferStmt &db) {
        int32_t mode = 1; // ON
        switch (db.mode) {
        case DepthBufferStmt::Mode::Off:
            mode = 0;
            break;
        case DepthBufferStmt::Mode::On:
            mode = 1;
            break;
        case DepthBufferStmt::Mode::Lock:
            mode = 2;
            break;
        case DepthBufferStmt::Mode::Clear:
            mode = 3;
            break;
        }
        std::string handle = db.handle ? ("static_cast<int64_t>(" + GenExpr(*db.handle) + ")") : "0LL";
        EmitLine("QBX::Graphics::DepthBuffer(" + std::to_string(mode) + ", " + handle + ");");
    }

    inline void CodeGenerator::GenPutImage(const PutImageStmt &pi) {
        auto genCoord = [this](const Coordinate &coord, bool isX, bool given) -> std::string {
            if (!given) {
                return "0.0f";
            }
            return GenCoordinate(coord, isX);
        };

        std::string x1 = genCoord(pi.destStart, true, pi.destCoordGiven);
        std::string y1 = genCoord(pi.destStart, false, pi.destCoordGiven);
        std::string x2 = genCoord(pi.destEnd, true, pi.destRectGiven);
        std::string y2 = genCoord(pi.destEnd, false, pi.destRectGiven);

        std::string sx1 = genCoord(pi.sourceStart, true, pi.sourceCoordGiven);
        std::string sy1 = genCoord(pi.sourceStart, false, pi.sourceCoordGiven);
        std::string sx2 = genCoord(pi.sourceEnd, true, pi.sourceRectGiven);
        std::string sy2 = genCoord(pi.sourceEnd, false, pi.sourceRectGiven);

        std::string source = pi.sourceHandle ? ("static_cast<int64_t>(" + GenExpr(*pi.sourceHandle) + ")") : "0LL";
        std::string dest = pi.destHandle ? ("static_cast<int64_t>(" + GenExpr(*pi.destHandle) + ")") : "0LL";

        uint32_t flags = 0;
        if (pi.destCoordGiven) {
            flags |= 1u;
        }
        if (pi.destRectGiven) {
            flags |= 2u;
        }
        if (pi.sourceCoordGiven) {
            flags |= 4u;
        }
        if (pi.sourceRectGiven) {
            flags |= 8u;
        }
        if (pi.smooth) {
            flags |= 16u;
        }

        EmitLine("QBX::Graphics::PutImage(" + source + ", " + dest + ", " + x1 + ", " + y1 + ", " + x2 + ", " + y2 + ", " + sx1 + ", " + sy1 + ", " + sx2 +
                 ", " + sy2 + ", " + std::to_string(flags) + "u);");
    }

    inline void CodeGenerator::GenOnError(const OnErrorStmt &oe) {
        // ON LOCAL ERROR semantics (PDS 7.1): the guard is only meaningful inside a procedure.
        // At module level it behaves like plain ON ERROR (no RAII auto-restore).
        // The guard itself is emitted proactively at the procedure entry by GenSubDef/GenFunctionDef
        // (via ProcBodyHasLocalError pre-scan), so the lambda below is a no-op in the common path.
        const bool inProc = !subStack.empty() || !functionStack.empty();
        auto emitLocalGuard = [&]() {
            if (oe.isLocal && inProc && !localErrGuardEmittedInProc) {
                // This branch is a safety net; normally the guard is pre-emitted by GenSubDef/GenFunctionDef.
                EmitLine("QBX::LocalErrorScope __qbc_local_err_guard_" + std::to_string(++localErrGuardCounter) + "{};");
                localErrGuardEmittedInProc = true;
            }
        };

        switch (oe.mode) {
        case OnErrorStmt::Mode::Disable:
            emitLocalGuard();
            EmitLine("QBX::Error::SetGotoLine(0);");
            // For plain ON ERROR GOTO 0 also clear the handler history stack.
            // For ON LOCAL ERROR GOTO 0 inside a procedure we do NOT clear the stack.
            if (!oe.isLocal || !inProc) {
                EmitLine("QBX::Error::ClearHandlerHistory();");
            }
            break;
        case OnErrorStmt::Mode::ResumeNext:
            emitLocalGuard();
            EmitLine("QBX::Error::SetGotoLine(-1);");
            break;
        case OnErrorStmt::Mode::GotoLabel:
            if (oe.label.has_value()) {
                int64_t handlerId = EnsureErrorHandlerId(oe.label.value());
                if (oe.isLocal) {
                    localHandlerIds.insert(handlerId);
                    emitLocalGuard();
                }
                EmitLine("QBX::Error::SetGotoLine(" + std::to_string(handlerId) + ");");
            }
            break;
        case OnErrorStmt::Mode::NewHandler:
            if (oe.label.has_value()) {
                int64_t handlerId = EnsureErrorHandlerId(oe.label.value());
                EmitLine("QBX::Error::PushHandlerHistory(QBX::Error::GetGotoLine());");
                EmitLine("QBX::Error::SetGotoLine(" + std::to_string(handlerId) + ");");
            }
            break;
        case OnErrorStmt::Mode::LastHandler:
            EmitLine("if (QBX::Error::HasHandlerHistory()) {");
            {
                EmitLine("int64_t __qbc_last_handler = 0;");
                EmitLine("if (QBX::Error::PopHandlerHistory(__qbc_last_handler)) {");
                {
                    EmitLine("QBX::Error::SetGotoLine(__qbc_last_handler);");
                }
                EmitLine("}");
            }
            EmitLine("} else {");
            {
                EmitLine("QBX::Error::SetGotoLine(0);");
            }
            EmitLine("}");
            break;
        }
    }

    inline void CodeGenerator::GenResume(const ResumeStmt &res) {
        if (InEventHandlerThunk()) {
            return;
        }
        if (inErrorHandlerThunk) {
            if (res.resumeNext) {
                EmitLine("return 1;");
                return;
            }
            if (!res.label.has_value()) {
                EmitLine("return 2;");
                return;
            }
            int64_t handlerId = EnsureErrorHandlerId(res.label.value());
            EmitLine("return -" + std::to_string(handlerId) + ";");
            return;
        }

        EmitLine("if (!QBX::Error::IsHandling()) { QBX::Error::Raise(QBX::Error::Code::ResumeWithoutError); }");
        EmitLine("QBX::Error::SetHandling(false);");
        EmitLine("QBX::Error::SetErr(QBX::Error::Code::NoError);");

        if (res.resumeNext) {
            EmitLine("if (__qbc_resume_next_stmt != 0) { __qbc_resume_stmt = __qbc_resume_next_stmt; goto __qbc_resume_dispatch; }");
            EmitLine("QBX::Error::Raise(QBX::Error::Code::NoResume);");
            return;
        }

        if (res.label.has_value()) {
            EmitLine("goto " + MangleLabel(res.label.value()) + ";");
            return;
        }

        EmitLine("if (__qbc_resume_retry_stmt != 0) { __qbc_resume_stmt = __qbc_resume_retry_stmt; goto __qbc_resume_dispatch; }");
        EmitLine("QBX::Error::Raise(QBX::Error::Code::NoResume);");
    }

    inline void CodeGenerator::GenError(const ErrorStmt &err) {
        if (err.code) {
            EmitLine("QBX::Error::Raise(static_cast<QBX::Error::Code>(" + GenExpr(*err.code) + "));");
        } else {
            EmitLine("QBX::Error::Raise(QBX::Error::Code::IllegalFunctionCall);");
        }
    }

    inline void CodeGenerator::GenAssert(const AssertStmt &assertStmt) {
        if (!opts.metadata || !opts.metadata->assertsEnabled || !IsCheckingAt(assertStmt.location)) {
            return;
        }

        std::string condExpr = "static_cast<bool>(" + GenExpr(*assertStmt.condition) + ")";
        std::string msgExpr = assertStmt.message ? GenExpr(*assertStmt.message) : "QBX::DString()";
        const std::string includedFile = assertStmt.location.file.empty() ? sourcePath : assertStmt.location.file;
        const int32_t sourceLine = assertStmt.location.line > 0 ? assertStmt.location.line : 0;
        const std::string consoleFlag = opts.metadata->assertsConsole ? "true" : "false";

        EmitLine("QBX::Error::Assert(" + condExpr + ", " + msgExpr + ", " + consoleFlag + ", " + std::to_string(sourceLine) + ", \"" +
                 EscapeCppStringLiteral(includedFile) + "\", \"" + EscapeCppStringLiteral(sourcePath) + "\");");
    }

    inline std::string CodeGenerator::GenCastedCallExpr(const std::vector<ExprPtr> &args, std::string_view func, const std::vector<std::string> &argTypes) {
        std::string result(func);
        result += "(";
        for (std::size_t i = 0; i < args.size(); ++i) {
            if (i > 0) {
                result += ", ";
            }
            if (i < argTypes.size() && !argTypes[i].empty()) {
                result += "static_cast<" + argTypes[i] + ">(" + GenExpr(*args[i]) + ")";
            } else {
                result += GenExpr(*args[i]);
            }
        }
        result += ")";
        return result;
    }

    inline std::string CodeGenerator::GenCastedCall(const CallStmt &call, std::string_view func, const std::vector<std::string> &argTypes) {
        return GenCastedCallExpr(call.args, func, argTypes) + ";";
    }

    inline std::string CodeGenerator::GenExpr(const Expr &expr) {
        if (auto *lit = dynamic_cast<const IntLiteralExpr *>(&expr)) {
            return GenIntLiteral(*lit);
        }
        if (auto *lit = dynamic_cast<const FloatLiteralExpr *>(&expr)) {
            return GenFloatLiteral(*lit);
        }
        if (auto *lit = dynamic_cast<const StringLiteralExpr *>(&expr)) {
            return GenStringLiteral(*lit);
        }
        if (auto *var = dynamic_cast<const VariableExpr *>(&expr)) {
            return GenVariable(*var);
        }
        if (auto *unary = dynamic_cast<const UnaryExpr *>(&expr)) {
            return GenUnary(*unary);
        }
        if (auto *bin = dynamic_cast<const BinaryExpr *>(&expr)) {
            return GenBinary(*bin);
        }
        if (auto *call = dynamic_cast<const CallExpr *>(&expr)) {
            return GenCall(*call);
        }
        if (auto *idx = dynamic_cast<const IndexExpr *>(&expr)) {
            return GenIndex(*idx);
        }
        if (auto *mem = dynamic_cast<const MemberExpr *>(&expr)) {
            return GenMember(*mem);
        }
        if (auto *cast = dynamic_cast<const CastExpr *>(&expr)) {
            return GenCast(*cast);
        }
        if (auto *typeLit = dynamic_cast<const TypeLiteralExpr *>(&expr)) {
            (void)typeLit;
            return "0";
        }
        if (auto *initList = dynamic_cast<const InitializerListExpr *>(&expr)) {
            return GenTypedInitializerList(*initList, initList->type.get());
        }
        return "0";
    }

    inline std::string CodeGenerator::GenIntLiteral(const IntLiteralExpr &lit) {
        auto emitSigned = [](int64_t value) -> std::string {
            if (value == std::numeric_limits<int64_t>::min()) {
                return "static_cast<int64_t>(0x8000000000000000ULL)";
            }
            return "static_cast<int64_t>(" + std::to_string(value) + "LL)";
        };

        auto emitUnsignedFromBits = [](uint64_t bits) -> std::string {
            std::ostringstream ss;
            ss << "static_cast<uint64_t>(0x" << std::hex << std::uppercase << bits << "ULL)";
            return ss.str();
        };

        if (lit.type && lit.type->IsUnsigned()) {
            return emitUnsignedFromBits(static_cast<uint64_t>(lit.value));
        }
        return emitSigned(lit.value);
    }

    inline std::string CodeGenerator::GenFloatLiteral(const FloatLiteralExpr &lit) {
        return FormatCppFloatLiteral(lit.value, lit.type ? lit.type->kind : TypeRef::Kind::Double);
    }

    inline std::string CodeGenerator::GenStringLiteral(const StringLiteralExpr &lit) {
        return "QBX::DString(\"" + EscapeCppStringLiteral(lit.value) + "\", " + std::to_string(lit.value.size()) + "LL)";
    }

    inline std::string CodeGenerator::GenVariable(const VariableExpr &var) {
        if (var.tokenKind == TokenKind::KwOn) {
            return "QBX::QBTrue";
        }
        if (var.tokenKind == TokenKind::KwOff) {
            return "QBX::QBFalse";
        }

        switch (var.builtinId) {
        case BuiltinId::AutoDisplay:
            return "QBX::Graphics::AutoDisplay()";
        case BuiltinId::Blend:
            return "QBX::Graphics::BlendEnabled(static_cast<int64_t>(-1))";
        case BuiltinId::Blink:
            return "QBX::Graphics::BlinkEnabled()";
        case BuiltinId::Display:
            return "static_cast<int64_t>(QBX::Graphics::GetDisplayHandle())";
        case BuiltinId::BackgroundColor:
            return "QBX::Graphics::BackgroundColor()";
        case BuiltinId::FreeTimer:
            return "static_cast<int32_t>(QBX::Timer::AllocateTimer())";
        case BuiltinId::NoneValue:
            return "static_cast<int64_t>(-1)";
        case BuiltinId::PixelSize:
            return "QBX::Graphics::GetPixelSize(-1)";
        case BuiltinId::GlGetError:
            return "QBX::Gl::GetError()";
        case BuiltinId::GluNewQuadric:
            return "QBX::Gl::GluNewQuadric()";
        case BuiltinId::GluNewTess:
            return "QBX::Gl::GluNewTess()";
        case BuiltinId::GluNewNurbsRenderer:
            return "QBX::Gl::GluNewNurbsRenderer()";
        default:
            break;
        }

        if (var.builtinId == BuiltinId::Console) {
            return "QBX::Graphics::ConsoleImageHandle()";
        }
        if (var.builtinId == BuiltinId::ControlChr) {
            return "QBX::Console::ControlChr()";
        }
        if (var.builtinId == BuiltinId::ConsoleInput) {
            return "QBX::Console::ConsoleInput()";
        }
        if (var.builtinId == BuiltinId::Cinp) {
            return "QBX::Console::Cinp()";
        }
        if (var.builtinId == BuiltinId::MouseInput) {
            return "QBX::Input::MouseInput()";
        }
        if (var.builtinId == BuiltinId::MouseX) {
            return "QBX::Input::MouseX()";
        }
        if (var.builtinId == BuiltinId::MouseY) {
            return "QBX::Input::MouseY()";
        }
        if (var.builtinId == BuiltinId::MouseWheel) {
            return "QBX::Input::MouseWheel(0)";
        }
        if (var.builtinId == BuiltinId::MouseDisabled) {
            return "QBX::Input::MouseDisabled()";
        }
        if (var.builtinId == BuiltinId::MouseHidden) {
            return "QBX::Input::MouseHidden()";
        }
        if (var.builtinId == BuiltinId::MouseMovementX) {
            return "QBX::Input::MouseMovementX()";
        }
        if (var.builtinId == BuiltinId::MouseMovementY) {
            return "QBX::Input::MouseMovementY()";
        }
        if (var.builtinId == BuiltinId::KeyHit) {
            return "QBX::Input::KeyHit()";
        }
        if (var.builtinId == BuiltinId::CapsLock) {
            return "QBX::Input::CapsLock()";
        }
        if (var.builtinId == BuiltinId::NumLock) {
            return "QBX::Input::NumLock()";
        }
        if (var.builtinId == BuiltinId::ScrollLock) {
            return "QBX::Input::ScrollLock()";
        }
        if (var.builtinId == BuiltinId::Dest) {
            return "static_cast<int64_t>(QBX::Graphics::GetDest())";
        }
        if (var.builtinId == BuiltinId::Source) {
            return "static_cast<int64_t>(QBX::Graphics::GetSource())";
        }
        if (var.builtinId == BuiltinId::Width) {
            return "QBX::Console::ScreenWidth()";
        }
        if (var.builtinId == BuiltinId::Height) {
            return "QBX::Console::ScreenHeight()";
        }
        if (var.builtinId == BuiltinId::KeepBackground) {
            return "static_cast<int64_t>(1LL)";
        }
        if (var.builtinId == BuiltinId::OnlyBackground) {
            return "static_cast<int64_t>(2LL)";
        }
        if (var.builtinId == BuiltinId::FillBackground) {
            return "static_cast<int64_t>(3LL)";
        }
        if (var.builtinId == BuiltinId::PrintMode) {
            return "static_cast<int64_t>(QBX::Graphics::GetPrintMode(static_cast<int64_t>(-2147483648LL)))";
        }
        if (var.builtinId == BuiltinId::Font) {
            return "static_cast<int64_t>(QBX::Graphics::GetFont(static_cast<int64_t>(-2147483648LL)))";
        }
        if (var.builtinId == BuiltinId::FontWidth) {
            return "QBX::Graphics::FontWidth()";
        }
        if (var.builtinId == BuiltinId::FontHeight) {
            return "QBX::Graphics::FontHeight()";
        }
        if (var.builtinId == BuiltinId::UFontHeight) {
            return "QBX::Graphics::UFontHeight()";
        }
        if (var.builtinId == BuiltinId::ULineSpacing) {
            return "QBX::Graphics::ULineSpacing()";
        }
        if (var.builtinId == BuiltinId::LogMinLevel) {
            return "QBX::Log::GetMinLevel()";
        }
        if (var.builtinId == BuiltinId::Resize) {
            return "QBX::Input::Resize()";
        }
        if (var.builtinId == BuiltinId::ResizeWidth) {
            return "QBX::Input::ResizeWidth()";
        }
        if (var.builtinId == BuiltinId::ResizeHeight) {
            return "QBX::Input::ResizeHeight()";
        }
        if (var.builtinId == BuiltinId::Devices) {
            return "QBX::Input::Devices()";
        }
        if (var.builtinId == BuiltinId::ScreenX) {
            return "QBX::Graphics::ScreenX()";
        }
        if (var.builtinId == BuiltinId::ScreenY) {
            return "QBX::Graphics::ScreenY()";
        }
        if (var.builtinId == BuiltinId::ScreenExists) {
            return "QBX::Graphics::ScreenExists()";
        }
        if (var.builtinId == BuiltinId::ScreenImage) {
            return "QBX::Graphics::ScreenImage()";
        }
        if (var.builtinId == BuiltinId::ScreenIcon) {
            return "QBX::Graphics::ScreenIcon()";
        }
        if (var.builtinId == BuiltinId::ScreenImage) {
            return "QBX::Graphics::ScreenImage()";
        }
        if (var.builtinId == BuiltinId::DesktopWidth) {
            return "QBX::Graphics::DesktopWidth()";
        }
        if (var.builtinId == BuiltinId::DesktopHeight) {
            return "QBX::Graphics::DesktopHeight()";
        }
        if (var.builtinId == BuiltinId::DesktopRefreshRate) {
            return "QBX::Graphics::DesktopRefreshRate()";
        }
        if (var.builtinId == BuiltinId::WindowHandle) {
            return "QBX::Graphics::WindowHandle(0)";
        }
        if (var.builtinId == BuiltinId::WindowHasFocus) {
            return "QBX::Graphics::WindowHasFocus()";
        }
        if (var.builtinId == BuiltinId::TitleDollar) {
            return "QBX::Graphics::Title()";
        }
        if (var.builtinId == BuiltinId::Rnd) {
            return "QBX::Random::Rnd()";
        }
        if (var.builtinId == BuiltinId::Pi) {
            return "QBX::Math::Pi<double>()";
        }
        if (var.builtinId == BuiltinId::Files) {
            return "QBX::FileSystem::Files()";
        }
        if (var.builtinId == BuiltinId::FreeFile) {
            return "QBX::FileSystem::FreeFile()";
        }
        if (var.builtinId == BuiltinId::Csrlin) {
            return "static_cast<int32_t>(QBX::Console::CursorRow())";
        }
        if (var.builtinId == BuiltinId::Err) {
            return "QBX::Error::Number()";
        }
        if (var.builtinId == BuiltinId::Erl) {
            return "QBX::Error::Line()";
        }
        if (var.builtinId == BuiltinId::ErrorLine) {
            return "QBX::Error::Line()";
        }
        if (var.builtinId == BuiltinId::InclErrorLine) {
            return "QBX::Error::IncludedLine()";
        }
        if (var.builtinId == BuiltinId::InclErrorFile) {
            return "QBX::Error::IncludedFile()";
        }
        if (var.builtinId == BuiltinId::ErrorFile) {
            return "QBX::Error::File()";
        }
        if (var.builtinId == BuiltinId::ErrorMessage) {
            return "QBX::Error::Message()";
        }
        if (var.builtinId == BuiltinId::Inkey) {
            return "QBX::Input::Inkey()";
        }
        if (var.builtinId == BuiltinId::Clipboard) {
            return "QBX::System::Clipboard()";
        }
        if (var.builtinId == BuiltinId::ClipboardImage) {
            return "QBX::System::ClipboardImage()";
        }
        if (var.builtinId == BuiltinId::Date) {
            return "QBX::Clock::Date()";
        }
        if (var.builtinId == BuiltinId::Time) {
            return "QBX::Clock::Time()";
        }
        if (var.builtinId == BuiltinId::Uptime) {
            return "QBX::Clock::Uptime()";
        }
        if (std::string inlined = ResolveConstInlineValue(var.name); !inlined.empty()) {
            return inlined;
        }

        // First try collected local variables (function scopes are popped after semantic analysis).
        // Use the mangled name derived from the resolved type so a$ only matches a$ and not a%.
        std::string expectedVarName;
        if (var.type) {
            expectedVarName = MangleVar(var.name, *var.type);
        } else {
            expectedVarName = MangleVar(var.name, TypeRefValueFromSuffix(var.name));
        }
        auto varIt =
            std::find_if(functionLocalVariables.begin(), functionLocalVariables.end(), [&](const LocalVarInfo &info) { return info.name == expectedVarName; });
        if (varIt != functionLocalVariables.end()) {
            return varIt->name;
        }

        Symbol *symbol = FindVariableOrConstSymbol(var.name);

        if (symbol && symbol->kind == SymbolKind::Constant) {
            const TypeRef &type = symbol->type ? *symbol->type : *BuiltinType::Single();
            if (symbol->constIsStr || type.IsString()) {
                return "QBX::DString(\"" + EscapeCppStringLiteral(symbol->constStr) + "\", " + std::to_string(symbol->constStr.size()) + "LL)";
            }
            if (symbol->constIsFloat || type.kind == TypeRef::Kind::Single || type.kind == TypeRef::Kind::Double || type.kind == TypeRef::Kind::Float) {
                return "static_cast<" + type.CppTypeName() + ">(" + FormatCppFloatLiteral(symbol->constFloat, type.kind) + ")";
            }
            if (type.IsUnsigned()) {
                std::ostringstream ss;
                ss << "static_cast<" << type.CppTypeName() << ">(0x" << std::hex << std::uppercase << static_cast<uint64_t>(symbol->constInt) << "ULL)";
                return ss.str();
            }
            if (symbol->constInt == std::numeric_limits<int64_t>::min()) {
                return "static_cast<" + type.CppTypeName() + ">(0x8000000000000000ULL)";
            }
            return "static_cast<" + type.CppTypeName() + ">(" + std::to_string(symbol->constInt) + "LL)";
        }

        if (symbol && symbol->kind == SymbolKind::Function) {
            if (!functionStack.empty()) {
                const FunctionDefStmt &currentFn = *functionStack.back();
                std::string currentUpper = QBX::String::ToUpper(currentFn.name);
                std::string symbolUpper = QBX::String::ToUpper(symbol->name);
                if (currentUpper == symbolUpper) {
                    return MangleVar(currentFn.name, currentFn.returnType);
                }
            }
            // An unparenthesised function name in an expression is a call with no
            // explicit arguments. Route through GenCall so default values and BYREF
            // temporaries are handled the same as an explicit Foo%() call.
            CallExpr call;
            call.location = var.location;
            call.name = symbol->name;
            call.type = symbol->type ? symbol->type : BuiltinType::Single();
            return GenCall(call);
        }

        if (symbol) {
            std::string mangled = MangleVar(symbol->name, symbol->type ? *symbol->type : *BuiltinType::Single());
            if (!symbol->commonBlock.empty()) {
                mangled = "COMMON_" + QBX::String::ToUpperIdentifier(symbol->commonBlock) + "::" + mangled;
            }
            return mangled;
        }

        if (var.builtinId == BuiltinId::Command) {
            return "QBX::System::Command()";
        }
        if (var.builtinId == BuiltinId::Cwd) {
            return "QBX::System::CurrentDirectory()";
        }
        if (var.builtinId == BuiltinId::CommandCount) {
            return "static_cast<int64_t>(QBX::System::CommandCount())";
        }
        if (var.builtinId == BuiltinId::CompileDate) {
            return "QBX::DString(__DATE__)";
        }
        if (var.builtinId == BuiltinId::CompileTime) {
            return "QBX::DString(__TIME__)";
        }
        if (var.builtinId == BuiltinId::CompilerVersion) {
            return "QBX::DString(\"" + EscapeCppStringLiteral(QBC::VersionString) + "\")";
        }

        if (!var.name.empty() && (var.name[0] == '_' || var.builtinId == BuiltinId::Timer)) {
            if (var.builtinId == BuiltinId::Timer) {
                return "static_cast<double>(QBX::Clock::Timer())";
            }
            if (var.builtinId == BuiltinId::StartDir) {
                return "QBX::System::StartDirectory()";
            }
            if (var.builtinId == BuiltinId::OperatingSystem) {
                return "QBX::System::OperatingSystem()";
            }
            if (var.builtinId == BuiltinId::DroppedFile) {
                return "QBX::Graphics::DroppedFile(0)";
            }
            if (var.builtinId == BuiltinId::TotalDroppedFiles) {
                return "QBX::Graphics::TotalDroppedFiles()";
            }
            if (var.builtinId == BuiltinId::EnvironCount) {
                return "static_cast<int64_t>(QBX::System::EnvironmentCount())";
            }
            if (var.type && var.type->IsString()) {
                return "QBX::DString(\"\")";
            }
            return "static_cast<int64_t>(0)";
        }

        if (var.type) {
            return MangleVar(var.name, *var.type);
        }

        std::shared_ptr<TypeRef> inferredType = TypeRefFromSuffix(var.name);
        if (!inferredType) {
            inferredType = BuiltinType::Single();
        }
        return MangleVar(var.name, *inferredType);
    }

    inline std::string CodeGenerator::GenUnary(const UnaryExpr &unary) {
        std::string operand = GenExpr(*unary.operand);
        if (unary.op == TokenKind::Plus) {
            return "(+" + operand + ")";
        }
        if (unary.op == TokenKind::Minus) {
            return "(-" + operand + ")";
        }
        if (unary.op == TokenKind::KwNot) {
            std::string bitType = unary.type ? unary.type->CppTypeName() : "int32_t";
            return "QBX::OpNot(static_cast<" + bitType + ">(" + operand + "))";
        }
        if (unary.op == TokenKind::KwExtNegate) {
            return "QBX::OpNegate(" + operand + ")";
        }
        return "(" + operand + ")";
    }

    inline std::string CodeGenerator::GenBinary(const BinaryExpr &bin) {
        std::string lhs = GenExpr(*bin.left);
        std::string rhs = GenExpr(*bin.right);
        switch (bin.op) {
        case TokenKind::Plus:
            if (bin.type && bin.type->IsString()) {
                // Ensure fixed-length strings and mixed string operands are converted
                // to DString before concatenation, since FString has no operator+.
                return "(QBX::DString(" + lhs + ") + QBX::DString(" + rhs + "))";
            }
            return "(" + lhs + " + " + rhs + ")";
        case TokenKind::Minus:
            return "(" + lhs + " - " + rhs + ")";
        case TokenKind::Star:
            return "(" + lhs + " * " + rhs + ")";
        case TokenKind::Slash:
            return "QBX::OpDiv(static_cast<double>(" + lhs + "), static_cast<double>(" + rhs + "))";
        case TokenKind::Backslash:
            return "QBX::OpIDiv(static_cast<int64_t>(" + lhs + "), static_cast<int64_t>(" + rhs + "))";
        case TokenKind::KwMod:
            return "QBX::OpMod(static_cast<int64_t>(" + lhs + "), static_cast<int64_t>(" + rhs + "))";
        case TokenKind::Caret:
            return "QBX::OpPow(static_cast<double>(" + lhs + "), static_cast<double>(" + rhs + "))";
        case TokenKind::Eq:
            return "QBX::ToQBBool(" + lhs + " == " + rhs + ")";
        case TokenKind::NotEq:
            return "QBX::ToQBBool(" + lhs + " != " + rhs + ")";
        case TokenKind::Lt:
            return "QBX::ToQBBool(" + lhs + " < " + rhs + ")";
        case TokenKind::LtEq:
            return "QBX::ToQBBool(" + lhs + " <= " + rhs + ")";
        case TokenKind::Gt:
            return "QBX::ToQBBool(" + lhs + " > " + rhs + ")";
        case TokenKind::GtEq:
            return "QBX::ToQBBool(" + lhs + " >= " + rhs + ")";
        case TokenKind::KwAnd:
        case TokenKind::KwOr:
        case TokenKind::KwXor:
        case TokenKind::KwEqv:
        case TokenKind::KwImp: {
            std::string bitType = bin.type ? bin.type->CppTypeName() : "int32_t";
            std::string opName;
            switch (bin.op) {
            case TokenKind::KwAnd:
                opName = "OpAnd";
                break;
            case TokenKind::KwOr:
                opName = "OpOr";
                break;
            case TokenKind::KwXor:
                opName = "OpXor";
                break;
            case TokenKind::KwEqv:
                opName = "OpEqv";
                break;
            case TokenKind::KwImp:
                opName = "OpImp";
                break;
            default:
                break;
            }
            // Wrap in a lambda to force left-to-right evaluation of lhs and rhs.
            return "[&]() { auto __lhs = static_cast<" + bitType + ">(" + lhs + "); auto __rhs = static_cast<" + bitType + ">(" + rhs +
                   "); return QBX::" + opName + "(__lhs, __rhs); }()";
        }
        case TokenKind::KwExtAndAlso:
            // Short-circuit: only evaluate rhs if lhs is true.
            return "QBX::ToQBBool(QBX::ToQBBool(" + lhs + ") && QBX::ToQBBool(" + rhs + "))";
        case TokenKind::KwExtOrElse:
            // Short-circuit: only evaluate rhs if lhs is false.
            return "QBX::ToQBBool(QBX::ToQBBool(" + lhs + ") || QBX::ToQBBool(" + rhs + "))";
        case TokenKind::Shl:
        case TokenKind::Shr:
        case TokenKind::Rol:
        case TokenKind::Ror: {
            std::string bitType = bin.type ? bin.type->CppTypeName() : "int32_t";
            std::string opName;
            if (bin.op == TokenKind::Rol)
                opName = "Rol";
            else if (bin.op == TokenKind::Ror)
                opName = "Ror";
            else if (bin.op == TokenKind::Shl)
                opName = "Shl";
            else
                opName = "Shr";
            return "QBX::Math::" + opName + "<" + bitType + ">(static_cast<" + bitType + ">(" + lhs + "), static_cast<int64_t>(" + rhs + "))";
        }
        default:
            return "(" + lhs + " + " + rhs + ")";
        }
    }

    inline std::string CodeGenerator::BuildUserCallExpr(const std::string &name, const std::vector<ExprPtr> &args, Symbol *procSymbol,
                                                        const SourceLocation &loc) {
        if (!procSymbol || (procSymbol->kind != SymbolKind::Sub && procSymbol->kind != SymbolKind::Function)) {
            return "";
        }

        std::string procName;
        std::vector<ParamDecl> extParams;

        if (procSymbol->kind == SymbolKind::Sub) {
            procName = MangleSub(name);
        } else {
            TypeRef returnType = procSymbol->type ? *procSymbol->type : TypeRef{};
            if (returnType.kind == TypeRef::Kind::Unknown) {
                returnType = TypeRefValueFromSuffix(name);
            }
            procName = MangleFunction(name, returnType);
        }

        // Build ParamDecls from the (merged) symbol parameters so that default values
        // supplied by a declaration are available even if the definition omits them.
        if (!procSymbol->params.empty()) {
            extParams.reserve(procSymbol->params.size());
            for (const auto &p : procSymbol->params) {
                ParamDecl pd;
                pd.name = p.name;
                pd.type = p.type ? *p.type : TypeRef{};
                pd.isArray = p.isArray;
                pd.arrayDimensions = p.arrayDimensions;
                pd.byVal = p.byVal;
                pd.isConst = p.isConst;
                pd.defaultValue = p.defaultValue;
                extParams.push_back(std::move(pd));
            }
        }
        const std::vector<ParamDecl> *paramSource = extParams.empty() ? nullptr : &extParams;

        size_t argCount = args.size();
        size_t targetCount = paramSource ? paramSource->size() : argCount;

        bool needsByRefTemps = false;
        std::vector<std::pair<std::string, std::string>> builtArgs; // (expr, tempDecl)
        builtArgs.reserve(targetCount);
        for (size_t i = 0; i < targetCount; ++i) {
            const ParamDecl *param = (paramSource && i < paramSource->size()) ? &(*paramSource)[i] : nullptr;
            const Expr *arg = (i < argCount && args[i]) ? args[i].get() : nullptr;

            std::string tempDecl;
            std::string argExpr;
            if (param) {
                if (!arg && !param->defaultValue) {
                    sink.Error("missing argument for call", loc);
                    argExpr = "{}";
                } else {
                    argExpr = BuildCallArg(*param, arg, tempDecl, procSymbol->isExternal);
                }
            } else {
                if (arg) {
                    argExpr = GenExpr(*arg);
                } else {
                    sink.Error("missing argument for call", loc);
                    argExpr = "{}";
                }
            }

            if (!tempDecl.empty()) {
                needsByRefTemps = true;
            }
            builtArgs.emplace_back(std::move(argExpr), std::move(tempDecl));
        }

        auto formatCall = [&builtArgs, &procName](bool inLambda) {
            std::ostringstream ss;
            if (inLambda) {
                ss << "return ";
            }
            ss << procName << "(";
            for (size_t i = 0; i < builtArgs.size(); ++i) {
                if (i) {
                    ss << ", ";
                }
                ss << builtArgs[i].first;
            }
            ss << ")";
            return ss.str();
        };

        if (needsByRefTemps) {
            std::ostringstream lambda;
            lambda << "([&]() {";
            for (const auto &arg : builtArgs) {
                if (!arg.second.empty()) {
                    lambda << " " << arg.second;
                }
            }
            lambda << " " << formatCall(true) << "; }())";
            return lambda.str();
        }

        return formatCall(false);
    }

    inline std::string CodeGenerator::GenCall(const CallExpr &call) {
#define QBC_GL_BUILTIN(...)
#define QBC_GL_FUNCTION(id, name, cpp, typeRef, min, max, ...)                                                                                                 \
    if (call.builtinId == BuiltinId::id) {                                                                                                                     \
        return GenCastedCallExpr(call.args, "QBX::Gl::" #cpp, {__VA_ARGS__});                                                                                  \
    }
#include "gl_builtins.inc"
#undef QBC_GL_BUILTIN
#undef QBC_GL_FUNCTION

        // Helpers for math builtins that are overloaded by argument type.
        auto mathResultType = [&]() -> std::string { return call.type ? call.type->CppTypeName() : std::string("double"); };
        auto mathArg = [&](const Expr &arg) -> std::string {
            if (call.builtinId == BuiltinId::Abs || call.builtinId == BuiltinId::Sgn || call.builtinId == BuiltinId::Int || call.builtinId == BuiltinId::Fix) {
                return GenExpr(arg);
            }
            return "static_cast<" + mathResultType() + ">(" + GenExpr(arg) + ")";
        };

        if (call.builtinId == BuiltinId::Blend) {
            std::string handle = !call.args.empty() && call.args[0] ? GenExpr(*call.args[0]) : "-1";
            return "QBX::Graphics::BlendEnabled(static_cast<int64_t>(" + handle + "))";
        }
        if (call.builtinId == BuiltinId::Blink) {
            return "QBX::Graphics::BlinkEnabled()";
        }
        if (call.builtinId == BuiltinId::Alpha || call.builtinId == BuiltinId::Red || call.builtinId == BuiltinId::Green || call.builtinId == BuiltinId::Blue) {
            if (!call.args.empty()) {
                std::string color = GenExpr(*call.args[0]);
                std::string handle = (call.args.size() > 1 && call.args[1]) ? GenExpr(*call.args[1]) : "0";
                const char *method = "";
                switch (call.builtinId) {
                case BuiltinId::Alpha:
                    method = "Alpha";
                    break;
                case BuiltinId::Red:
                    method = "Red";
                    break;
                case BuiltinId::Green:
                    method = "Green";
                    break;
                case BuiltinId::Blue:
                    method = "Blue";
                    break;
                default:
                    break;
                }
                return "QBX::Graphics::" + std::string(method) + "(static_cast<uint32_t>(" + color + "), static_cast<int64_t>(" + handle + "))";
            }
        }
        if (call.builtinId == BuiltinId::Adler32 && !call.args.empty()) {
            return "static_cast<int64_t>(QBX::Codec::Adler32(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::Crc32 && !call.args.empty()) {
            return "static_cast<int64_t>(QBX::Codec::Crc32(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::Md5 && !call.args.empty()) {
            return "QBX::Codec::Md5(" + GenExpr(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::Sha1 && !call.args.empty()) {
            return "QBX::Codec::Sha1(" + GenExpr(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::Sha256 && !call.args.empty()) {
            return "QBX::Codec::Sha256(" + GenExpr(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::FileExists && !call.args.empty()) {
            return "QBX::FileSystem::FileExists(" + GenExpr(*call.args[0]) + ".Data())";
        }
        if (call.builtinId == BuiltinId::DirExists && !call.args.empty()) {
            return "QBX::FileSystem::DirExists(" + GenExpr(*call.args[0]) + ".Data())";
        }
        if (call.builtinId == BuiltinId::Files) {
            if (call.args.empty()) {
                return "QBX::FileSystem::Files()";
            }
            return "QBX::FileSystem::Files(" + GenExpr(*call.args[0]) + ".Data())";
        }
        if (call.builtinId == BuiltinId::Dir && !call.args.empty()) {
            return "QBX::FileSystem::Dir(" + GenExpr(*call.args[0]) + ".Data())";
        }
        if (call.builtinId == BuiltinId::FullPath && !call.args.empty()) {
            return "QBX::FileSystem::FullPath(" + GenExpr(*call.args[0]) + ".Data())";
        }

        if (call.builtinId == BuiltinId::Environ && !call.args.empty()) {
            return "QBX::DString(QBX::System::GetEnv(" + GenExpr(*call.args[0]) + ".Data()))";
        }
        if (call.builtinId == BuiltinId::EnvironCount && call.args.empty()) {
            return "static_cast<int64_t>(QBX::System::EnvironmentCount())";
        }

        if (call.builtinId == BuiltinId::Mki && !call.args.empty()) {
            return "QBX::String::Mki(static_cast<int16_t>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::Mkl && !call.args.empty()) {
            return "QBX::String::Mkl(static_cast<int32_t>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::Mks && !call.args.empty()) {
            return "QBX::String::Mks(static_cast<float>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::Mkd && !call.args.empty()) {
            return "QBX::String::Mkd(static_cast<double>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::MksMbf && !call.args.empty()) {
            return "QBX::String::MksMbf(static_cast<float>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::MkdMbf && !call.args.empty()) {
            return "QBX::String::MkdMbf(static_cast<double>(" + GenExpr(*call.args[0]) + "))";
        }

        if (call.builtinId == BuiltinId::Cvi && !call.args.empty()) {
            return "QBX::String::Cvi(" + GenExpr(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::Cvl && !call.args.empty()) {
            return "QBX::String::Cvl(" + GenExpr(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::Cvs && !call.args.empty()) {
            return "QBX::String::Cvs(" + GenExpr(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::Cvd && !call.args.empty()) {
            return "QBX::String::Cvd(" + GenExpr(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::CvsMbf && !call.args.empty()) {
            return "QBX::String::CvsMbf(" + GenExpr(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::CvdMbf && !call.args.empty()) {
            return "QBX::String::CvdMbf(" + GenExpr(*call.args[0]) + ")";
        }

        if (call.builtinId == BuiltinId::MemImage && !call.args.empty()) {
            std::string handleExpr = GenExpr(*call.args[0]);
            std::string flagsExpr = call.args.size() > 1 ? GenExpr(*call.args[1]) : "0";
            return "QBX::Memory::ImageBlock(static_cast<int64_t>(" + handleExpr + "), static_cast<int32_t>(" + flagsExpr + "))";
        }
        if (call.builtinId == BuiltinId::MemNew && !call.args.empty()) {
            std::string sizeExpr = GenExpr(*call.args[0]);
            return "QBX::Memory::New(static_cast<int64_t>(" + sizeExpr + "), " + (IsCheckingAt(call.location) ? "true" : "false") + ")";
        }
        if (call.builtinId == BuiltinId::MemExists && !call.args.empty() && call.args[0]) {
            return "static_cast<int32_t>(QBX::Memory::Exists(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::Width) {
            if (call.args.empty()) {
                return "QBX::Console::ScreenWidth()";
            }
            return "QBX::Graphics::GetWidth(static_cast<int64_t>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::Height) {
            if (call.args.empty()) {
                return "QBX::Console::ScreenHeight()";
            }
            return "QBX::Graphics::GetHeight(static_cast<int64_t>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::PixelSize) {
            std::string handle = (call.args.empty() || !call.args[0]) ? "-1" : GenExpr(*call.args[0]);
            return "QBX::Graphics::GetPixelSize(static_cast<int64_t>(" + handle + "))";
        }
        if (call.builtinId == BuiltinId::NewImage && !call.args.empty()) {
            std::string w = call.args.size() > 0 ? GenExpr(*call.args[0]) : "0";
            std::string h = call.args.size() > 1 ? GenExpr(*call.args[1]) : "0";
            std::string bpp = call.args.size() > 2 ? GenExpr(*call.args[2]) : "32";
            return "QBX::Graphics::NewImage(static_cast<int64_t>(" + w + "), static_cast<int64_t>(" + h + "), static_cast<int32_t>(" + bpp + "))";
        }
        if (call.builtinId == BuiltinId::CopyImage && !call.args.empty()) {
            std::string source = call.args.size() > 0 ? GenExpr(*call.args[0]) : "0";
            std::string mode = call.args.size() > 1 ? GenExpr(*call.args[1]) : "32";
            return "QBX::Graphics::CopyImage(static_cast<int64_t>(" + source + "), static_cast<int32_t>(" + mode + "))";
        }
        if (call.builtinId == BuiltinId::LoadImage && !call.args.empty()) {
            std::string filename = GenExpr(*call.args[0]);
            std::string mode = (call.args.size() > 1 && call.args[1]) ? GenExpr(*call.args[1]) : "32";
            std::string requirements = (call.args.size() > 2 && call.args[2]) ? GenExpr(*call.args[2]) : "QBX::DString()";
            return "QBX::Graphics::LoadImage(" + filename + ", static_cast<int32_t>(" + mode + "), " + requirements + ")";
        }
        if (call.builtinId == BuiltinId::LoadFont && !call.args.empty()) {
            std::string filename = GenExpr(*call.args[0]);
            std::string size = call.args.size() > 1 ? GenExpr(*call.args[1]) : "16";
            std::string style = call.args.size() > 2 ? GenExpr(*call.args[2]) : "QBX::DString()";
            return "QBX::Graphics::LoadFont(" + filename + ", static_cast<int64_t>(" + size + "), " + style + ".Data())";
        }
        if (call.builtinId == BuiltinId::KeepBackground) {
            return "static_cast<int64_t>(1LL)";
        }
        if (call.builtinId == BuiltinId::OnlyBackground) {
            return "static_cast<int64_t>(2LL)";
        }
        if (call.builtinId == BuiltinId::FillBackground) {
            return "static_cast<int64_t>(3LL)";
        }
        if (call.builtinId == BuiltinId::PrintMode) {
            std::string arg = call.args.empty() ? "static_cast<int64_t>(-2147483648LL)" : GenExpr(*call.args[0]);
            return "static_cast<int64_t>(QBX::Graphics::GetPrintMode(static_cast<int64_t>(" + arg + ")))";
        }
        if (call.builtinId == BuiltinId::Font) {
            std::string arg = call.args.empty() ? "static_cast<int64_t>(-2147483648LL)" : GenExpr(*call.args[0]);
            return "static_cast<int64_t>(QBX::Graphics::GetFont(static_cast<int64_t>(" + arg + ")))";
        }
        if (call.builtinId == BuiltinId::FontWidth && !call.args.empty()) {
            return "QBX::Graphics::FontWidth(static_cast<int64_t>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::FontHeight && !call.args.empty()) {
            return "QBX::Graphics::FontHeight(static_cast<int64_t>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::UFontHeight && !call.args.empty()) {
            return "QBX::Graphics::UFontHeight(static_cast<int64_t>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::ULineSpacing && !call.args.empty()) {
            return "QBX::Graphics::ULineSpacing(static_cast<int64_t>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::LogMinLevel) {
            return "QBX::Log::GetMinLevel()";
        }
        if (call.builtinId == BuiltinId::MapUnicode && !call.args.empty()) {
            return "QBX::Graphics::GetMapUnicode(static_cast<int64_t>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::FontWidth) {
            return "QBX::Graphics::FontWidth()";
        }
        if (call.builtinId == BuiltinId::FontHeight) {
            return "QBX::Graphics::FontHeight()";
        }
        if (call.builtinId == BuiltinId::UFontHeight) {
            return "QBX::Graphics::UFontHeight()";
        }
        if (call.builtinId == BuiltinId::ULineSpacing) {
            return "QBX::Graphics::ULineSpacing()";
        }
        if (call.builtinId == BuiltinId::PrintWidth && !call.args.empty()) {
            std::string text = GenExpr(*call.args[0]);
            std::string image = call.args.size() > 1 && call.args[1] ? GenExpr(*call.args[1]) : "static_cast<int64_t>(-1)";
            return "QBX::Graphics::PrintWidth(" + text + ".Data(), static_cast<int64_t>(" + image + "))";
        }
        if (call.builtinId == BuiltinId::UPrintWidth && !call.args.empty()) {
            std::string text = GenExpr(*call.args[0]);
            std::string encoding = (call.args.size() > 1 && call.args[1]) ? GenExpr(*call.args[1]) : "0";
            std::string font = (call.args.size() > 2 && call.args[2]) ? GenExpr(*call.args[2]) : "static_cast<int64_t>(-1)";
            return "QBX::Graphics::UPrintWidth(" + text + ".Data(), static_cast<int32_t>(" + encoding + "), static_cast<int64_t>(" + font + "))";
        }
        if (call.builtinId == BuiltinId::UCharPos && !call.args.empty()) {
            std::string text = GenExpr(*call.args[0]);
            std::string ptrExpr = "nullptr";
            std::string sizeExpr = "0";

            if (call.args.size() > 1 && call.args[1]) {
                GenGetPutArrayArg(*call.args[1], true, ptrExpr, sizeExpr);
            }

            std::string encoding = (call.args.size() > 2 && call.args[2]) ? GenExpr(*call.args[2]) : "0";
            std::string font = (call.args.size() > 3 && call.args[3]) ? GenExpr(*call.args[3]) : "static_cast<int64_t>(-1)";

            return "QBX::Graphics::UCharPos(" + text + ".Data(), " + ptrExpr + ", " + sizeExpr + ", static_cast<int32_t>(" + encoding +
                   "), static_cast<int64_t>(" + font + "))";
        }
        if (call.builtinId == BuiltinId::SndOpen && !call.args.empty()) {
            std::string source = GenExpr(*call.args[0]);
            std::string mode = call.args.size() > 1 ? GenExpr(*call.args[1]) : "QBX::DString()";
            return "QBX::Audio::Open(" + source + ", " + mode + ")";
        }
        if (call.builtinId == BuiltinId::SndCopy && !call.args.empty()) {
            return "QBX::Audio::Copy(static_cast<int64_t>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::SndLen && !call.args.empty()) {
            return "QBX::Audio::Len(static_cast<int64_t>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::SndGetPos && !call.args.empty()) {
            return "QBX::Audio::GetPos(static_cast<int64_t>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::SndNew && !call.args.empty()) {
            std::string frames = GenExpr(*call.args[0]);
            std::string channels = call.args.size() > 1 ? GenExpr(*call.args[1]) : "1";
            std::string bits = call.args.size() > 2 ? GenExpr(*call.args[2]) : "32";
            std::string sampleRate = call.args.size() > 3 ? GenExpr(*call.args[3]) : "0";
            return "QBX::Audio::New(static_cast<int64_t>(" + frames + "), static_cast<int32_t>(" + channels + "), static_cast<int32_t>(" + bits +
                   "), static_cast<int64_t>(" + sampleRate + "))";
        }
        if (call.builtinId == BuiltinId::SndOpenRaw) {
            return "QBX::Audio::OpenRaw()";
        }
        if (call.builtinId == BuiltinId::SndPlaying && !call.args.empty()) {
            return "QBX::Audio::IsPlaying(static_cast<int64_t>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::SndPaused && !call.args.empty()) {
            return "QBX::Audio::IsPaused(static_cast<int64_t>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::SndRate) {
            return "QBX::Audio::Rate()";
        }
        if (call.builtinId == BuiltinId::SndRawLen) {
            std::string handle = (call.args.size() > 0 && call.args[0]) ? GenExpr(*call.args[0]) : "0";
            return "QBX::Audio::RawLen(static_cast<int64_t>(" + handle + "))";
        }
        if (call.builtinId == BuiltinId::MemSound && !call.args.empty()) {
            std::string handle = GenExpr(*call.args[0]);
            std::string targetChannel = call.args.size() > 1 ? GenExpr(*call.args[1]) : "0";
            return "QBX::Audio::MemSound(static_cast<int64_t>(" + handle + "), static_cast<int32_t>(" + targetChannel + "))";
        }
        if (call.builtinId == BuiltinId::Play) {
            // PLAY(voice&) function form; MML statement form is handled in GenCallStmt.
            std::string voice = !call.args.empty() && call.args[0] ? GenExpr(*call.args[0]) : "0";
            return "QBX::Audio::PlayRemaining(static_cast<int32_t>(" + voice + "))";
        }
        if (call.builtinId == BuiltinId::Point) {
            if (call.args.size() >= 2) {
                std::string x = GenExpr(*call.args[0]);
                std::string y = GenExpr(*call.args[1]);
                return "static_cast<int64_t>(QBX::Graphics::Point(static_cast<int64_t>(" + x + "), static_cast<int64_t>(" + y + ")))";
            }
            if (call.args.size() == 1) {
                std::string mode = GenExpr(*call.args[0]);
                return "static_cast<double>(QBX::Graphics::PointCoord(static_cast<int32_t>(" + mode + ")))";
            }
        }
        if (call.builtinId == BuiltinId::PMap && call.args.size() >= 2) {
            std::string coord = GenExpr(*call.args[0]);
            std::string mode = GenExpr(*call.args[1]);
            return "static_cast<float>(QBX::Graphics::PMap(static_cast<float>(" + coord + "), static_cast<int32_t>(" + mode + ")))";
        }
        if (call.builtinId == BuiltinId::Rgba32 && call.args.size() >= 4) {
            std::string r = GenExpr(*call.args[0]);
            std::string g = GenExpr(*call.args[1]);
            std::string b = GenExpr(*call.args[2]);
            std::string a = GenExpr(*call.args[3]);
            return "QBX::Graphics::RGB(static_cast<int32_t>(" + r + "), static_cast<int32_t>(" + g + "), static_cast<int32_t>(" + b +
                   "), static_cast<int32_t>(" + a + "), 0, true)";
        }
        if (call.builtinId == BuiltinId::Hsb32 && call.args.size() >= 3) {
            std::string h = GenExpr(*call.args[0]);
            std::string s = GenExpr(*call.args[1]);
            std::string b = GenExpr(*call.args[2]);
            return "QBX::Graphics::HSB(static_cast<int32_t>(" + h + "), static_cast<int32_t>(" + s + "), static_cast<int32_t>(" + b + "))";
        }
        if (call.builtinId == BuiltinId::Hsba32 && call.args.size() >= 4) {
            std::string h = GenExpr(*call.args[0]);
            std::string s = GenExpr(*call.args[1]);
            std::string b = GenExpr(*call.args[2]);
            std::string a = GenExpr(*call.args[3]);
            return "QBX::Graphics::HSBA(static_cast<int32_t>(" + h + "), static_cast<int32_t>(" + s + "), static_cast<int32_t>(" + b +
                   "), static_cast<int32_t>(" + a + "))";
        }
        if (call.builtinId == BuiltinId::Hue32 && !call.args.empty()) {
            return "QBX::Graphics::Hue(static_cast<uint32_t>(" + GenExpr(*call.args[0]) + "), 0)";
        }
        if (call.builtinId == BuiltinId::Saturation32 && !call.args.empty()) {
            return "QBX::Graphics::Saturation(static_cast<uint32_t>(" + GenExpr(*call.args[0]) + "), 0)";
        }
        if (call.builtinId == BuiltinId::Brightness32 && !call.args.empty()) {
            return "QBX::Graphics::Brightness(static_cast<uint32_t>(" + GenExpr(*call.args[0]) + "), 0)";
        }
        if (call.builtinId == BuiltinId::Red32 && !call.args.empty()) {
            return "static_cast<int32_t>((static_cast<uint32_t>(" + GenExpr(*call.args[0]) + ") >> 16) & 0xFF)";
        }
        if (call.builtinId == BuiltinId::Green32 && !call.args.empty()) {
            return "static_cast<int32_t>((static_cast<uint32_t>(" + GenExpr(*call.args[0]) + ") >> 8) & 0xFF)";
        }
        if (call.builtinId == BuiltinId::Blue32 && !call.args.empty()) {
            return "static_cast<int32_t>(static_cast<uint32_t>(" + GenExpr(*call.args[0]) + ") & 0xFF)";
        }
        if (call.builtinId == BuiltinId::Alpha32 && !call.args.empty()) {
            return "static_cast<int32_t>((static_cast<uint32_t>(" + GenExpr(*call.args[0]) + ") >> 24) & 0xFF)";
        }
        if (call.builtinId == BuiltinId::BackgroundColor) {
            std::string handle = (!call.args.empty() && call.args[0]) ? GenExpr(*call.args[0]) : "-1";
            return "QBX::Graphics::BackgroundColor(static_cast<int64_t>(" + handle + "))";
        }

        if (call.builtinId == BuiltinId::MemGet && call.args.size() >= 3) {
            if (auto *typeLit = dynamic_cast<const TypeLiteralExpr *>(call.args[2].get())) {
                const bool checking = IsCheckingAt(call.location);
                const std::string offsetExpr = call.args[1] ? GenExpr(*call.args[1]) : "0";
                const std::string typeName = typeLit->typeValue.CppTypeName();
                if (checking) {
                    const std::string memExpr = call.args[0] ? GenExpr(*call.args[0]) : "QBX::type_mem_block{}";
                    return "QBX::Memory::GetChecked<" + typeName + ">(" + memExpr + ", static_cast<intptr_t>(" + offsetExpr + "))";
                }
                return "QBX::Memory::Get<" + typeName + ">(static_cast<intptr_t>(" + offsetExpr + "))";
            }
        }

        if (Symbol *directSymbol = symbols.Lookup(call.name, SymbolKind::Array)) {
            if (directSymbol->type && directSymbol->type->IsArray()) {
                // Delegate to GenArrayIndex, which handles fixed arrays, dynamic DArray
                // variables, and std::span parameter arrays correctly.
                return GenArrayIndex(call.name, call.args);
            }

            if (directSymbol->kind != SymbolKind::Function && directSymbol->kind != SymbolKind::Sub) {
                const TypeRef &valueType = directSymbol->type ? *directSymbol->type : *BuiltinType::Single();
                std::string base = MangleVar(directSymbol->name, valueType);
                if (!directSymbol->commonBlock.empty()) {
                    base = "COMMON_" + QBX::String::ToUpperIdentifier(directSymbol->commonBlock) + "::" + base;
                }
                if (call.args.empty()) {
                    return base;
                }
                return base + "[static_cast<size_t>(" + GenExpr(*call.args[0]) + ")]";
            }
        }

        if ((call.builtinId == BuiltinId::Lbound || call.builtinId == BuiltinId::Ubound) && !call.args.empty()) {
            const Expr *arrayArg = call.args[0].get();

            // Determine dimension index (1-based, default 1)
            int32_t dimIndex = 1;
            if (call.args.size() >= 2) {
                if (auto *dimLit = dynamic_cast<const IntLiteralExpr *>(call.args[1].get())) {
                    dimIndex = static_cast<int32_t>(dimLit->value);
                }
            }
            if (dimIndex < 1) {
                dimIndex = 1;
            }
            const std::string dimSuffix = std::to_string(dimIndex - 1);

            auto compileTimeBound = [&](const TypeRef &type) -> std::string {
                if (static_cast<std::size_t>(dimIndex) <= type.dimensions.size()) {
                    const TypeRef::Dimension &dim = type.dimensions[static_cast<std::size_t>(dimIndex - 1)];
                    return "static_cast<int32_t>(" + std::string(call.builtinId == BuiltinId::Lbound ? std::to_string(dim.lower) : std::to_string(dim.upper)) +
                           ")";
                }
                return "0";
            };

            if (arrayArg && arrayArg->type && arrayArg->type->IsArray()) {
                const TypeRef &type = *arrayArg->type;
                if (type.IsFixedArray()) {
                    return compileTimeBound(type);
                }

                std::string exprCode = GenExpr(*arrayArg);
                std::string lowerExpr = exprCode + ".LowerBound(static_cast<std::size_t>(" + dimSuffix + "LL))";
                std::string sizeExpr = exprCode + ".Size(static_cast<std::size_t>(" + dimSuffix + "LL))";

                if (call.builtinId == BuiltinId::Lbound) {
                    return "static_cast<int32_t>(" + lowerExpr + ")";
                }
                return "static_cast<int32_t>(static_cast<int64_t>(" + lowerExpr + ") + static_cast<int64_t>(" + sizeExpr + ") - 1LL)";
            }

            return "0";
        }

        if (call.builtinId == BuiltinId::Len && !call.args.empty()) {
            // LEN(TypeName) — query the byte size of a type by name
            // LEN(arr.member()) — empty-index access on an array field.
            // Use the semantic byte size, not C++ sizeof, so fixed arrays with
            // non-zero lower bounds (which contain an extra offset slot) report
            // the correct number of data bytes.
            if (auto *typeLit = dynamic_cast<const TypeLiteralExpr *>(call.args[0].get())) {
                return "static_cast<int64_t>(" + BasicTypeSizeExpr(typeLit->typeValue) + ")";
            }
            if (auto *memArg = dynamic_cast<const MemberExpr *>(call.args[0].get())) {
                if (memArg->type && memArg->type->IsArray() && memArg->type->dynamicArray && memArg->type->elementType) {
                    const std::string exprCode = GenExpr(*memArg);
                    return "static_cast<int64_t>(" + exprCode + ".size() * sizeof(" + memArg->type->elementType->CppTypeName() + "))";
                }
            }
            if (auto *argIdx = dynamic_cast<const IndexExpr *>(call.args[0].get())) {
                if (argIdx->indices.empty() && argIdx->object && argIdx->object->type && argIdx->object->type->IsArray()) {
                    const TypeRef &arrType = *argIdx->object->type;
                    if (arrType.dynamicArray && arrType.elementType) {
                        const std::string exprCode = GenExpr(*argIdx->object);
                        return "static_cast<int64_t>(" + exprCode + ".size() * sizeof(" + arrType.elementType->CppTypeName() + "))";
                    }
                    return "static_cast<int64_t>(" + BasicTypeSizeExpr(arrType) + ")";
                }
            }
            if (auto *varArg = dynamic_cast<const VariableExpr *>(call.args[0].get())) {
                Symbol *sym = symbols.Lookup(varArg->name);
                if (sym && sym->kind == SymbolKind::Array && sym->type && sym->type->IsArray() && sym->type->dynamicArray && sym->type->elementType) {
                    std::string arrayVarName = MangleVar(sym->name, *sym->type);
                    if (!sym->commonBlock.empty()) {
                        arrayVarName = "COMMON_" + QBX::String::ToUpperIdentifier(sym->commonBlock) + "::" + arrayVarName;
                    }
                    return "static_cast<int64_t>(" + arrayVarName + ".size())";
                }
                if (!sym) {
                    TypeRef resolved;
                    if (TryResolveLenTypeToken(varArg->name, resolved)) {
                        return BasicTypeSizeExpr(resolved);
                    }
                }
            }
            // LEN(array()) — empty parens: return total byte size of all array elements
            if (auto *argCall = dynamic_cast<const CallExpr *>(call.args[0].get())) {
                if (argCall->args.empty()) {
                    Symbol *sym = symbols.Lookup(argCall->name, SymbolKind::Array);
                    if (sym && sym->type && sym->type->IsArray() && sym->type->elementType) {
                        std::string arrayVarName = MangleVar(sym->name, *sym->type);
                        if (!sym->commonBlock.empty()) {
                            arrayVarName = "COMMON_" + QBX::String::ToUpperIdentifier(sym->commonBlock) + "::" + arrayVarName;
                        }
                        if (sym->type->dynamicArray) {
                            return "static_cast<int64_t>(" + arrayVarName + ".size() * sizeof(" + sym->type->elementType->CppTypeName() + "))";
                        }
                        // Fixed arrays with non-zero lower bounds contain an extra offset slot
                        // in C++, so use the semantic dimension count rather than sizeof.
                        return "static_cast<int64_t>(" + BasicTypeSizeExpr(*sym->type) + ")";
                    }
                }
            }
            // Non-string expression: return the BASIC storage size of the expression type.
            if (call.args[0]->type) {
                const TypeRef &argType = *call.args[0]->type;
                // Fixed-length string: return the declared length, not runtime length
                if (argType.kind == TypeRef::Kind::FixedString) {
                    return std::to_string(argType.fixedLength);
                }
                if (argType.IsArray()) {
                    std::string countExpr = "static_cast<int64_t>(1)";
                    for (const TypeRef::Dimension &dim : argType.dimensions) {
                        countExpr = "(" + countExpr + " * static_cast<int64_t>(" + std::to_string((dim.upper - dim.lower) + 1) + "))";
                    }
                    return countExpr;
                }
                if (!argType.IsString()) {
                    return BasicTypeSizeExpr(argType);
                }
            }
            // Variable string: return runtime length
            return "static_cast<int64_t>(" + GenExpr(*call.args[0]) + ".Length())";
        }
        if (call.builtinId == BuiltinId::Offset && !call.args.empty()) {
            // _OFFSET(expr) returns the memory address of expr as uint64_t
            return "static_cast<uint64_t>(reinterpret_cast<uintptr_t>(&(" + GenExpr(*call.args[0]) + ")))";
        }
        if (call.builtinId == BuiltinId::Sadd && !call.args.empty()) {
            return "static_cast<intptr_t>(reinterpret_cast<uintptr_t>(" + GenExpr(*call.args[0]) + ".Data()))";
        }

        if (call.builtinId == BuiltinId::VarptrDollar && !call.args.empty()) {
            const Expr &arg = *call.args[0];
            char typeCode = 'I';
            if (arg.type) {
                switch (arg.type->kind) {
                case TypeRef::Kind::Integer:
                case TypeRef::Kind::UnsignedInteger:
                    typeCode = 'I';
                    break;
                case TypeRef::Kind::Long:
                case TypeRef::Kind::UnsignedLong:
                    typeCode = 'L';
                    break;
                case TypeRef::Kind::Integer64:
                case TypeRef::Kind::UnsignedInteger64:
                case TypeRef::Kind::Offset:
                case TypeRef::Kind::UnsignedOffset:
                    typeCode = 'Q';
                    break;
                case TypeRef::Kind::Single:
                    typeCode = 'S';
                    break;
                case TypeRef::Kind::Double:
                case TypeRef::Kind::Float:
                    typeCode = 'D';
                    break;
                case TypeRef::Kind::Byte:
                case TypeRef::Kind::UnsignedByte:
                    typeCode = 'B';
                    break;
                case TypeRef::Kind::String:
                    typeCode = 'T';
                    break;
                default:
                    typeCode = 'I';
                    break;
                }
            }
            return "QBX::Memory::VarPtrString(&(" + GenExpr(arg) + "), '" + typeCode + "')";
        }
        if (call.builtinId == BuiltinId::Stick && !call.args.empty()) {
            std::string arg0 = "static_cast<int32_t>(" + GenExpr(*call.args[0]) + ")";
            if (call.args.size() >= 2 && call.args[1]) {
                return "QBX::Input::Stick(" + arg0 + ", static_cast<int32_t>(" + GenExpr(*call.args[1]) + "), true)";
            }
            return "QBX::Input::Stick(" + arg0 + ")";
        }
        if (call.builtinId == BuiltinId::Strig && !call.args.empty()) {
            std::string arg0 = "static_cast<int32_t>(" + GenExpr(*call.args[0]) + ")";
            if (call.args.size() >= 2 && call.args[1]) {
                return "QBX::Input::Strig(" + arg0 + ", static_cast<int32_t>(" + GenExpr(*call.args[1]) + "), true)";
            }
            return "QBX::Input::Strig(" + arg0 + ")";
        }
        if (call.builtinId == BuiltinId::Varptr && !call.args.empty()) {
            return "static_cast<intptr_t>(reinterpret_cast<uintptr_t>(&(" + GenExpr(*call.args[0]) + ")))";
        }
        if (call.builtinId == BuiltinId::Varseg) {
            std::string evalArg;
            if (!call.args.empty() && call.args[0]) {
                evalArg = "static_cast<void>(" + GenExpr(*call.args[0]) + "); ";
            }
            return "([&]() -> intptr_t { " + evalArg + "QBX::Error::Raise(QBX::Error::Code::FeatureRemoved); return 0; }())";
        }
        if ((call.builtinId == BuiltinId::Mem || call.builtinId == BuiltinId::MemElement) && !call.args.empty()) {
            return GenMemBlockExpr(call, call.builtinId == BuiltinId::MemElement);
        }
        if (call.builtinId == BuiltinId::Left && call.args.size() >= 2) {
            return "QBX::DString::Left(" + GenExpr(*call.args[0]) + ", static_cast<int64_t>(" + GenExpr(*call.args[1]) + "))";
        }
        if (call.builtinId == BuiltinId::Right && call.args.size() >= 2) {
            return "QBX::DString::Right(" + GenExpr(*call.args[0]) + ", static_cast<int64_t>(" + GenExpr(*call.args[1]) + "))";
        }
        if (call.builtinId == BuiltinId::Space && !call.args.empty()) {
            return "QBX::String::Space(static_cast<int64_t>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::Chr && !call.args.empty()) {
            return "QBX::DString::Chr(static_cast<int64_t>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::Rnd) {
            if (call.args.empty()) {
                return "QBX::Random::Rnd()";
            }
            return "QBX::Random::Rnd(static_cast<float>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::Timer) {
            if (call.args.empty()) {
                return "static_cast<double>(QBX::Clock::Timer())";
            }
            return "static_cast<double>(QBX::Clock::Timer(static_cast<double>(" + GenExpr(*call.args[0]) + ")))";
        }
        if (call.builtinId == BuiltinId::CommandCount) {
            return "static_cast<int64_t>(QBX::System::CommandCount())";
        }
        if (call.builtinId == BuiltinId::CompileDate) {
            return "QBX::DString(__DATE__)";
        }
        if (call.builtinId == BuiltinId::CompileTime) {
            return "QBX::DString(__TIME__)";
        }
        if (call.builtinId == BuiltinId::CompilerVersion) {
            return "QBX::DString(\"" + EscapeCppStringLiteral(QBC::VersionString) + "\")";
        }
        if (call.builtinId == BuiltinId::Str && !call.args.empty()) {
            return "QBX::DString::Str(static_cast<double>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::UCase && !call.args.empty()) {
            return "QBX::DString::UCase(" + GenExpr(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::LCase && !call.args.empty()) {
            return "QBX::DString::LCase(" + GenExpr(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::Trim && !call.args.empty()) {
            return "QBX::DString::Trim(" + GenExpr(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::String && call.args.size() >= 2) {
            const std::string countExpr = "static_cast<int64_t>(" + GenExpr(*call.args[0]) + ")";
            if (call.args[1] && call.args[1]->type && call.args[1]->type->IsString()) {
                return "QBX::String::Repeat(" + countExpr + ", " + GenExpr(*call.args[1]) + ")";
            }
            return "QBX::String::Repeat(" + countExpr + ", static_cast<int64_t>(" + GenExpr(*call.args[1]) + "))";
        }
        if (call.builtinId == BuiltinId::ReadFile && !call.args.empty()) {
            return "QBX::FileSystem::ReadFile(" + GenExpr(*call.args[0]) + ".Data())";
        }
        if (call.builtinId == BuiltinId::DroppedFile) {
            if (call.args.empty()) {
                return "QBX::Graphics::DroppedFile(0)";
            }
            return "QBX::Graphics::DroppedFile(static_cast<int64_t>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::TotalDroppedFiles) {
            return "QBX::Graphics::TotalDroppedFiles()";
        }
        if (call.builtinId == BuiltinId::InputBox) {
            std::string title = (call.args.size() > 0 && call.args[0]) ? GenExpr(*call.args[0]) : "QBX::DString()";
            std::string message = (call.args.size() > 1 && call.args[1]) ? GenExpr(*call.args[1]) : "QBX::DString()";
            std::string defaultInput = (call.args.size() > 2 && call.args[2]) ? GenExpr(*call.args[2]) : "QBX::DString()";
            std::string hasDefault = (call.args.size() > 2 && call.args[2]) ? "true" : "false";
            return "QBX::Gui::InputBox(" + title + ", " + message + ", " + defaultInput + ", " + hasDefault + ")";
        }
        if (call.builtinId == BuiltinId::OpenFileDialog) {
            std::string title = (call.args.size() > 0 && call.args[0]) ? GenExpr(*call.args[0]) : "QBX::DString()";
            std::string defaultPath = (call.args.size() > 1 && call.args[1]) ? GenExpr(*call.args[1]) : "QBX::DString()";
            std::string filters = (call.args.size() > 2 && call.args[2]) ? GenExpr(*call.args[2]) : "QBX::DString()";
            std::string desc = (call.args.size() > 3 && call.args[3]) ? GenExpr(*call.args[3]) : "QBX::DString()";
            std::string multi = (call.args.size() > 4 && call.args[4]) ? "static_cast<bool>(" + GenExpr(*call.args[4]) + ")" : "false";
            return "QBX::Gui::OpenFileDialog(" + title + ", " + defaultPath + ", " + filters + ", " + desc + ", " + multi + ")";
        }
        if (call.builtinId == BuiltinId::SaveFileDialog) {
            std::string title = (call.args.size() > 0 && call.args[0]) ? GenExpr(*call.args[0]) : "QBX::DString()";
            std::string defaultPath = (call.args.size() > 1 && call.args[1]) ? GenExpr(*call.args[1]) : "QBX::DString()";
            std::string filters = (call.args.size() > 2 && call.args[2]) ? GenExpr(*call.args[2]) : "QBX::DString()";
            std::string desc = (call.args.size() > 3 && call.args[3]) ? GenExpr(*call.args[3]) : "QBX::DString()";
            return "QBX::Gui::SaveFileDialog(" + title + ", " + defaultPath + ", " + filters + ", " + desc + ")";
        }
        if (call.builtinId == BuiltinId::SelectFolderDialog) {
            std::string title = (call.args.size() > 0 && call.args[0]) ? GenExpr(*call.args[0]) : "QBX::DString()";
            std::string defaultPath = (call.args.size() > 1 && call.args[1]) ? GenExpr(*call.args[1]) : "QBX::DString()";
            return "QBX::Gui::SelectFolderDialog(" + title + ", " + defaultPath + ")";
        }
        if (call.builtinId == BuiltinId::ColorChooserDialog) {
            std::string title = (call.args.size() > 0 && call.args[0]) ? GenExpr(*call.args[0]) : "QBX::DString()";
            std::string defaultRGB = (call.args.size() > 1 && call.args[1]) ? GenExpr(*call.args[1]) : "0";
            return "QBX::Gui::ColorChooserDialog(" + title + ", static_cast<uint32_t>(" + defaultRGB + "))";
        }
        if (call.builtinId == BuiltinId::MessageBox) {
            std::string title = (call.args.size() > 0 && call.args[0]) ? GenExpr(*call.args[0]) : "QBX::DString()";
            std::string message = (call.args.size() > 1 && call.args[1]) ? GenExpr(*call.args[1]) : "QBX::DString()";
            std::string dialogType = (call.args.size() > 2 && call.args[2]) ? GenExpr(*call.args[2]) : "QBX::DString()";
            std::string icon = (call.args.size() > 3 && call.args[3]) ? GenExpr(*call.args[3]) : "QBX::DString()";
            std::string defaultButton = (call.args.size() > 4 && call.args[4]) ? "static_cast<int32_t>(" + GenExpr(*call.args[4]) + ")" : "1";
            return "static_cast<int32_t>(QBX::Gui::MessageBox(" + title + ", " + message + ", " + dialogType + ", " + icon + ", " + defaultButton + "))";
        }
        if (call.builtinId == BuiltinId::Base64Decode && !call.args.empty()) {
            return "QBX::Codec::Base64Decode(" + GenExpr(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::Base64Encode && !call.args.empty()) {
            return "QBX::Codec::Base64Encode(" + GenExpr(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::Inflate) {
            if (!call.args.empty()) {
                return "QBX::Codec::Inflate(" + GenExpr(*call.args[0]) + ")";
            }
        }
        if (call.builtinId == BuiltinId::Deflate) {
            if (!call.args.empty()) {
                std::string level = call.args.size() >= 2 ? "std::optional<int32_t>(static_cast<int32_t>(" + GenExpr(*call.args[1]) + "))" : "std::nullopt";
                return "QBX::Codec::Deflate(" + GenExpr(*call.args[0]) + ", " + level + ")";
            }
        }

        if (call.builtinId == BuiltinId::ShellHide && !call.args.empty()) {
            std::string commandExpr = GenExpr(*call.args[0]);
            return "QBX::Shell::Run(" + commandExpr + ".Data(), true, true)";
        }
        if (call.builtinId == BuiltinId::Shell && !call.args.empty()) {
            std::string commandExpr = GenExpr(*call.args[0]);
            return "QBX::Shell::Run(" + commandExpr + ".Data(), false, true)";
        }
        if (call.builtinId == BuiltinId::KeyDown && !call.args.empty()) {
            return "QBX::Input::KeyDown(static_cast<int32_t>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::Lof && !call.args.empty()) {
            return "QBX::IO::Lof(static_cast<int64_t>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::Loc && !call.args.empty()) {
            return "QBX::IO::Loc(static_cast<int64_t>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::MouseButton && !call.args.empty()) {
            return "QBX::Input::MouseButton(static_cast<int32_t>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::MouseHidden) {
            return "QBX::Input::MouseHidden()";
        }
        if (call.builtinId == BuiltinId::MouseMovementX) {
            return "QBX::Input::MouseMovementX()";
        }
        if (call.builtinId == BuiltinId::MouseMovementY) {
            return "QBX::Input::MouseMovementY()";
        }
        if (call.builtinId == BuiltinId::MouseDisabled) {
            return "QBX::Input::MouseDisabled()";
        }
        if (call.builtinId == BuiltinId::MouseWheel) {
            std::string axis = !call.args.empty() && call.args[0] ? GenExpr(*call.args[0]) : "0";
            return "QBX::Input::MouseWheel(static_cast<int32_t>(" + axis + "))";
        }
        if (call.builtinId == BuiltinId::Uptime) {
            return "QBX::Clock::Uptime()";
        }
        if (call.builtinId == BuiltinId::DesktopRefreshRate) {
            return "QBX::Graphics::DesktopRefreshRate()";
        }
        if (call.builtinId == BuiltinId::WindowHandle) {
            std::string handleType = !call.args.empty() && call.args[0] ? GenExpr(*call.args[0]) : "0";
            return "QBX::Graphics::WindowHandle(static_cast<int32_t>(" + handleType + "))";
        }
        if (call.builtinId == BuiltinId::Devices) {
            return "QBX::Input::Devices()";
        }
        if (call.builtinId == BuiltinId::DeviceInput) {
            if (call.args.empty()) {
                return "QBX::Input::DeviceInput()";
            }
            return "QBX::Input::DeviceInput(static_cast<int32_t>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::Device && !call.args.empty()) {
            return "QBX::Input::DeviceName(static_cast<int32_t>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::LastAxis && !call.args.empty()) {
            return "QBX::Input::LastAxis(static_cast<int32_t>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::LastButton && !call.args.empty()) {
            return "QBX::Input::LastButton(static_cast<int32_t>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::LastWheel && !call.args.empty()) {
            return "QBX::Input::LastWheel(static_cast<int32_t>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::Axis && !call.args.empty()) {
            return "QBX::Input::Axis(static_cast<int32_t>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::Button && !call.args.empty()) {
            return "QBX::Input::Button(static_cast<int32_t>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::ButtonChange && !call.args.empty()) {
            return "QBX::Input::ButtonChange(static_cast<int32_t>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::Wheel && !call.args.empty()) {
            return "QBX::Input::Wheel(static_cast<int32_t>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::CapsLock) {
            return "QBX::Input::CapsLock()";
        }
        if (call.builtinId == BuiltinId::NumLock) {
            return "QBX::Input::NumLock()";
        }
        if (call.builtinId == BuiltinId::ScrollLock) {
            return "QBX::Input::ScrollLock()";
        }
        if (call.builtinId == BuiltinId::ConsoleInput) {
            return "QBX::Console::ConsoleInput()";
        }
        if (call.builtinId == BuiltinId::Cinp) {
            return "QBX::Console::Cinp()";
        }
        if (call.builtinId == BuiltinId::Clipboard) {
            return "QBX::System::Clipboard()";
        }
        if (call.builtinId == BuiltinId::ClipboardImage) {
            return "QBX::System::ClipboardImage()";
        }
        if (call.builtinId == BuiltinId::Rgb) {
            std::string r = call.args.size() > 0 ? GenExpr(*call.args[0]) : "0";
            std::string g = call.args.size() > 1 ? GenExpr(*call.args[1]) : "0";
            std::string b = call.args.size() > 2 ? GenExpr(*call.args[2]) : "0";
            std::string a = call.args.size() > 3 ? GenExpr(*call.args[3]) : "255";
            return "static_cast<int64_t>(QBX::Graphics::RGB(static_cast<int32_t>(" + r + "), static_cast<int32_t>(" + g + "), static_cast<int32_t>(" + b +
                   "), static_cast<int32_t>(" + a + ")))";
        }
        if (call.builtinId == BuiltinId::Rgba && call.args.size() >= 4) {
            std::string r = GenExpr(*call.args[0]);
            std::string g = GenExpr(*call.args[1]);
            std::string b = GenExpr(*call.args[2]);
            std::string a = GenExpr(*call.args[3]);
            std::string handle = call.args.size() > 4 ? GenExpr(*call.args[4]) : "0";
            return "static_cast<int64_t>(QBX::Graphics::RGBA(static_cast<int32_t>(" + r + "), static_cast<int32_t>(" + g + "), static_cast<int32_t>(" + b +
                   "), static_cast<int32_t>(" + a + "), static_cast<int64_t>(" + handle + ")))";
        }
        if (call.builtinId == BuiltinId::DefaultColor) {
            const std::string handle = !call.args.empty() ? GenExpr(*call.args[0]) : "-1";
            return "static_cast<int64_t>(QBX::Graphics::DefaultColor(static_cast<int64_t>(" + handle + ")))";
        }
        if (call.builtinId == BuiltinId::ClearColor && call.args.size() <= 1) {
            const std::string handle = !call.args.empty() ? GenExpr(*call.args[0]) : "-1";
            return "QBX::Graphics::ClearColor(static_cast<int64_t>(" + handle + "))";
        }
        if (call.builtinId == BuiltinId::PaletteColor && (call.args.size() == 1 || call.args.size() == 2)) {
            const std::string attribute = GenExpr(*call.args[0]);
            const std::string handle = call.args.size() > 1 ? GenExpr(*call.args[1]) : "-1";
            return "static_cast<int64_t>(QBX::Graphics::PaletteColor(static_cast<int32_t>(" + attribute + "), static_cast<int64_t>(" + handle + ")))";
        }
        if (call.builtinId == BuiltinId::Rgb32) {
            if (call.args.size() == 1) {
                std::string v = GenExpr(*call.args[0]);
                return "QBX::Graphics::RGB(static_cast<int32_t>(" + v + "), static_cast<int32_t>(" + v + "), static_cast<int32_t>(" + v + "), 255, 0, true)";
            }
            if (call.args.size() == 2) {
                std::string v = GenExpr(*call.args[0]);
                std::string a = GenExpr(*call.args[1]);
                return "QBX::Graphics::RGB(static_cast<int32_t>(" + v + "), static_cast<int32_t>(" + v + "), static_cast<int32_t>(" + v +
                       "), static_cast<int32_t>(" + a + "), 0, true)";
            }
            std::string r = call.args.size() > 0 ? GenExpr(*call.args[0]) : "0";
            std::string g = call.args.size() > 1 ? GenExpr(*call.args[1]) : "0";
            std::string b = call.args.size() > 2 ? GenExpr(*call.args[2]) : "0";
            std::string a = call.args.size() > 3 ? GenExpr(*call.args[3]) : "255";
            return "QBX::Graphics::RGB(static_cast<int32_t>(" + r + "), static_cast<int32_t>(" + g + "), static_cast<int32_t>(" + b +
                   "), static_cast<int32_t>(" + a + "), 0, true)";
        }
        if (call.builtinId == BuiltinId::None && call.tokenKind == TokenKind::KwExtBuiltin && call.args.size() == 3) {
            std::string value = GenExpr(*call.args[0]);
            std::string minVal = GenExpr(*call.args[1]);
            std::string maxVal = GenExpr(*call.args[2]);
            return "((" + value + ") < (" + minVal + ") ? (" + minVal + ") : ((" + value + ") > (" + maxVal + ") ? (" + maxVal + ") : (" + value + ")))";
        }

        if (call.builtinId == BuiltinId::Screen) {
            if (call.args.size() >= 2) {
                return "static_cast<int32_t>(32)";
            }
            return "static_cast<int32_t>(0)";
        }
        if (call.builtinId == BuiltinId::Hex && !call.args.empty()) {
            std::string argExpr = GenExpr(*call.args[0]);
            TypeRef::Kind kind = call.args[0]->type ? call.args[0]->type->kind : TypeRef::Kind::Unknown;

            switch (kind) {
            case TypeRef::Kind::Byte:
            case TypeRef::Kind::UnsignedByte:
                return "QBX::DString::Hex(static_cast<int64_t>(static_cast<uint8_t>(" + argExpr + ")))";
            case TypeRef::Kind::Integer:
            case TypeRef::Kind::UnsignedInteger:
                return "QBX::DString::Hex(static_cast<int64_t>(static_cast<uint16_t>(" + argExpr + ")))";
            case TypeRef::Kind::Long:
            case TypeRef::Kind::UnsignedLong:
                return "QBX::DString::Hex(static_cast<int64_t>(static_cast<uint32_t>(" + argExpr + ")))";
            case TypeRef::Kind::Integer64:
            case TypeRef::Kind::UnsignedInteger64:
            case TypeRef::Kind::Offset:
            case TypeRef::Kind::UnsignedOffset:
                return "QBX::DString::Hex(static_cast<int64_t>((((static_cast<uint64_t>(" + argExpr +
                       ")) >> 16) == 0xFFFFFFFFFFFFULL) ? "
                       "((static_cast<uint64_t>(" +
                       argExpr + ")) & 0xFFFFULL) : (static_cast<uint64_t>(" + argExpr + "))))";
            default:
                return "QBX::DString::Hex(static_cast<int64_t>(" + argExpr + "))";
            }
        }
        if (call.builtinId == BuiltinId::Oct && !call.args.empty()) {
            std::string argExpr = GenExpr(*call.args[0]);
            TypeRef::Kind kind = call.args[0]->type ? call.args[0]->type->kind : TypeRef::Kind::Unknown;

            switch (kind) {
            case TypeRef::Kind::Byte:
            case TypeRef::Kind::UnsignedByte:
                return "QBX::DString::Oct(static_cast<int64_t>(static_cast<uint8_t>(" + argExpr + ")))";
            case TypeRef::Kind::Integer:
            case TypeRef::Kind::UnsignedInteger:
                return "QBX::DString::Oct(static_cast<int64_t>(static_cast<uint16_t>(" + argExpr + ")))";
            case TypeRef::Kind::Long:
            case TypeRef::Kind::UnsignedLong:
                return "QBX::DString::Oct(static_cast<int64_t>(static_cast<uint32_t>(" + argExpr + ")))";
            case TypeRef::Kind::Integer64:
            case TypeRef::Kind::UnsignedInteger64:
            case TypeRef::Kind::Offset:
            case TypeRef::Kind::UnsignedOffset:
                return "QBX::DString::Oct(static_cast<int64_t>((((static_cast<uint64_t>(" + argExpr +
                       ")) >> 16) == 0xFFFFFFFFFFFFULL) ? "
                       "((static_cast<uint64_t>(" +
                       argExpr + ")) & 0xFFFFULL) : (static_cast<uint64_t>(" + argExpr + "))))";
            default:
                return "QBX::DString::Oct(static_cast<int64_t>(" + argExpr + "))";
            }
        }
        if (call.builtinId == BuiltinId::Bin && !call.args.empty()) {
            std::string argExpr = GenExpr(*call.args[0]);
            TypeRef::Kind kind = call.args[0]->type ? call.args[0]->type->kind : TypeRef::Kind::Unknown;
            bool isLvalue = IsAssignableExpr(*call.args[0]);
            bool isLiteral = dynamic_cast<const IntLiteralExpr *>(call.args[0].get()) != nullptr;

            auto is64BitInteger = [](TypeRef::Kind k) {
                return k == TypeRef::Kind::Integer64 || k == TypeRef::Kind::UnsignedInteger64 || k == TypeRef::Kind::Offset ||
                       k == TypeRef::Kind::UnsignedOffset;
            };

            int32_t bits = 0;
            switch (kind) {
            case TypeRef::Kind::Byte:
            case TypeRef::Kind::UnsignedByte:
                bits = (isLvalue || isLiteral) ? 8 : 0;
                break;
            case TypeRef::Kind::Integer:
            case TypeRef::Kind::UnsignedInteger:
                bits = (isLvalue || isLiteral) ? 16 : 0;
                break;
            case TypeRef::Kind::Long:
            case TypeRef::Kind::UnsignedLong:
                bits = (isLvalue || isLiteral) ? 32 : 0;
                break;
            case TypeRef::Kind::Integer64:
            case TypeRef::Kind::UnsignedInteger64:
            case TypeRef::Kind::Offset:
            case TypeRef::Kind::UnsignedOffset:
                bits = isLvalue ? 64 : 0;
                break;
            default:
                return "QBX::DString::Bin(static_cast<long double>(" + argExpr + "))";
            }

            // For 64-bit integer literals (and expressions), passing bits=0 lets the runtime expand
            // to the smallest 16/32/64 boundary, matching QB64-PE's neg_bits=0 behavior for
            // non-reference _INTEGER64 arguments.  Smaller integer literals keep their type width.
            if (!isLvalue && isLiteral && is64BitInteger(kind)) {
                bits = 0;
            }

            return "QBX::DString::Bin(static_cast<int64_t>(static_cast<uint64_t>(" + argExpr + ")), " + std::to_string(bits) + ")";
        }
        if (call.builtinId == BuiltinId::Mid && call.args.size() >= 2) {
            std::string source = GenExpr(*call.args[0]);
            std::string start = GenExpr(*call.args[1]);
            if (call.args.size() >= 3) {
                return "QBX::DString::Mid(" + source + ", static_cast<int64_t>(" + start + "), static_cast<int64_t>(" + GenExpr(*call.args[2]) + "))";
            }
            return "QBX::DString::Mid(" + source + ", static_cast<int64_t>(" + start + "))";
        }
        if (call.builtinId == BuiltinId::ToStr && !call.args.empty()) {
            std::string argExpr = GenExpr(*call.args[0]);
            std::string digitsExpr = call.args.size() >= 2 ? ", static_cast<int32_t>(" + GenExpr(*call.args[1]) + ")" : "";
            TypeRef::Kind kind = call.args[0]->type ? call.args[0]->type->kind : TypeRef::Kind::Unknown;
            switch (kind) {
            case TypeRef::Kind::Byte:
            case TypeRef::Kind::Integer:
            case TypeRef::Kind::Long:
            case TypeRef::Kind::Integer64:
            case TypeRef::Kind::Offset:
                return "QBX::DString::ToStr(static_cast<int64_t>(" + argExpr + ")" + digitsExpr + ")";
            case TypeRef::Kind::UnsignedByte:
            case TypeRef::Kind::UnsignedInteger:
            case TypeRef::Kind::UnsignedLong:
            case TypeRef::Kind::UnsignedInteger64:
            case TypeRef::Kind::UnsignedOffset:
                return "QBX::DString::ToStr(static_cast<uint64_t>(" + argExpr + ")" + digitsExpr + ")";
            case TypeRef::Kind::Single:
                return "QBX::DString::ToStr(static_cast<float>(" + argExpr + ")" + digitsExpr + ")";
            case TypeRef::Kind::Double:
                return "QBX::DString::ToStr(static_cast<double>(" + argExpr + ")" + digitsExpr + ")";
            case TypeRef::Kind::Float:
                return "QBX::DString::ToStr(static_cast<long double>(" + argExpr + ")" + digitsExpr + ")";
            default:
                return "QBX::DString::ToStr(static_cast<double>(" + argExpr + ")" + digitsExpr + ")";
            }
        }
        if (call.builtinId == BuiltinId::Asc && !call.args.empty()) {
            std::string source = GenExpr(*call.args[0]);
            if (call.args.size() >= 2) {
                return "QBX::DString::Asc(" + source + ", static_cast<int64_t>(" + GenExpr(*call.args[1]) + "))";
            }
            return "QBX::DString::Asc(" + source + ")";
        }
        if ((call.builtinId == BuiltinId::Rol || call.builtinId == BuiltinId::Ror || call.builtinId == BuiltinId::Shl || call.builtinId == BuiltinId::Shr) &&
            call.args.size() >= 2) {
            std::string typeName = call.type ? call.type->CppTypeName() : "int32_t";
            std::string value = GenExpr(*call.args[0]);
            std::string shift = GenExpr(*call.args[1]);
            if (call.builtinId == BuiltinId::Rol) {
                return "QBX::Math::Rol<" + typeName + ">(static_cast<" + typeName + ">(" + value + "), static_cast<int64_t>(" + shift + "))";
            }
            if (call.builtinId == BuiltinId::Ror) {
                return "QBX::Math::Ror<" + typeName + ">(static_cast<" + typeName + ">(" + value + "), static_cast<int64_t>(" + shift + "))";
            }
            if (call.builtinId == BuiltinId::Shl) {
                return "QBX::Math::Shl<" + typeName + ">(static_cast<" + typeName + ">(" + value + "), static_cast<int64_t>(" + shift + "))";
            }
            return "QBX::Math::Shr<" + typeName + ">(static_cast<" + typeName + ">(" + value + "), static_cast<int64_t>(" + shift + "))";
        }
        if (call.builtinId == BuiltinId::ReadBit && call.args.size() >= 2) {
            std::string value = GenExpr(*call.args[0]);
            std::string bit = GenExpr(*call.args[1]);
            return "((static_cast<uint64_t>(" + value + ") & (1ULL << static_cast<uint64_t>(" + bit +
                   "))) != 0) ? static_cast<int32_t>(-1) : static_cast<int32_t>(0)";
        }
        if (call.builtinId == BuiltinId::SetBit && call.args.size() >= 2) {
            std::string value = GenExpr(*call.args[0]);
            std::string bit = GenExpr(*call.args[1]);
            return "static_cast<int64_t>(static_cast<uint64_t>(" + value + ") | (1ULL << static_cast<uint64_t>(" + bit + ")))";
        }
        if (call.builtinId == BuiltinId::ResetBit && call.args.size() >= 2) {
            std::string value = GenExpr(*call.args[0]);
            std::string bit = GenExpr(*call.args[1]);
            return "static_cast<int64_t>(static_cast<uint64_t>(" + value + ") & ~(1ULL << static_cast<uint64_t>(" + bit + ")))";
        }
        if (call.builtinId == BuiltinId::ToggleBit && call.args.size() >= 2) {
            std::string value = GenExpr(*call.args[0]);
            std::string bit = GenExpr(*call.args[1]);
            return "static_cast<int64_t>(static_cast<uint64_t>(" + value + ") ^ (1ULL << static_cast<uint64_t>(" + bit + ")))";
        }
        if (call.builtinId == BuiltinId::NewImage) {
            std::string w = call.args.size() > 0 ? GenExpr(*call.args[0]) : "640";
            std::string h = call.args.size() > 1 ? GenExpr(*call.args[1]) : "480";
            std::string bpp = call.args.size() > 2 ? GenExpr(*call.args[2]) : "32";
            return "QBX::Graphics::NewImage(static_cast<int64_t>(" + w + "), static_cast<int64_t>(" + h + "), static_cast<int32_t>(" + bpp + "))";
        }
        if (call.builtinId == BuiltinId::CopyImage) {
            std::string source = call.args.size() > 0 ? GenExpr(*call.args[0]) : "0";
            std::string mode = call.args.size() > 1 ? GenExpr(*call.args[1]) : "32";
            return "QBX::Graphics::CopyImage(static_cast<int64_t>(" + source + "), static_cast<int32_t>(" + mode + "))";
        }
        if (call.builtinId == BuiltinId::Dest) {
            if (call.args.empty()) {
                return "QBX::Graphics::GetDest()";
            }
            return "(QBX::Graphics::Dest(static_cast<int64_t>(" + GenExpr(*call.args[0]) + ")), QBX::Graphics::GetDest())";
        }
        if (call.builtinId == BuiltinId::Source) {
            if (call.args.empty()) {
                return "QBX::Graphics::GetSource()";
            }
            return "(QBX::Graphics::Source(static_cast<int64_t>(" + GenExpr(*call.args[0]) + ")), QBX::Graphics::GetSource())";
        }
        if (call.builtinId == BuiltinId::Iif) {
            if (call.args.size() != 3) {
                sink.Error("_IIF requires exactly 3 arguments", call.location);
                return "0";
            }
            return "((" + GenExpr(*call.args[0]) + ") ? (" + GenExpr(*call.args[1]) + ") : (" + GenExpr(*call.args[2]) + "))";
        }
        if (call.builtinId == BuiltinId::Embedded && call.args.size() == 1) {
            return "FUNC__EMBEDDED(" + GenExpr(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::OpenHost && !call.args.empty()) {
            return "QBX::Network::OpenHost(static_cast<std::string_view>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::OpenClient && !call.args.empty()) {
            return "QBX::Network::OpenClient(static_cast<std::string_view>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::ScreenImage) {
            std::string res = "QBX::Graphics::ScreenImage(";
            for (size_t i = 0; i < call.args.size(); i++) {
                if (i > 0)
                    res += ", ";
                if (call.args[i])
                    res += GenExpr(*call.args[i]);
                else
                    res += "std::nullopt";
            }
            res += ")";
            return res;
        }
        if (call.builtinId == BuiltinId::OpenConnection && !call.args.empty()) {
            return "QBX::Network::OpenConnection(static_cast<int64_t>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::Connected && !call.args.empty()) {
            return "static_cast<int32_t>(QBX::Network::Connected(static_cast<int64_t>(" + GenExpr(*call.args[0]) + ")))";
        }
        if (call.builtinId == BuiltinId::ConnectionAddress && !call.args.empty()) {
            return "QBX::Network::ConnectionAddress(static_cast<int64_t>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::StatusCode && !call.args.empty()) {
            return "QBX::Network::StatusCode(static_cast<int64_t>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::EncodeURL && !call.args.empty()) {
            return "QBX::Network::EncodeURL(static_cast<std::string_view>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::DecodeURL && !call.args.empty()) {
            return "QBX::Network::DecodeURL(static_cast<std::string_view>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::InputDollar && !call.args.empty()) {
            std::string count = "static_cast<int64_t>(" + GenExpr(*call.args[0]) + ")";
            std::string fileNum = call.args.size() > 1 ? "static_cast<int64_t>(" + GenExpr(*call.args[1]) + ")" : "0";
            return "QBX::Console::InputString(" + count + ", " + fileNum + ")";
        }

        if (call.builtinId == BuiltinId::StrCmp && call.args.size() == 2) {
            std::string a = GenExpr(*call.args[0]);
            std::string b = GenExpr(*call.args[1]);
            return "static_cast<int32_t>(QBX::String::Compare(" + a + ", " + b + "))";
        }
        if (call.builtinId == BuiltinId::StrICmp && call.args.size() == 2) {
            std::string a = GenExpr(*call.args[0]);
            std::string b = GenExpr(*call.args[1]);
            return "static_cast<int32_t>(QBX::String::ICompare(" + a + ", " + b + "))";
        }
        if (call.builtinId == BuiltinId::Instr && call.args.size() >= 2) {
            if (call.args.size() >= 3) {
                return "QBX::DString::InStr(static_cast<int64_t>(" + GenExpr(*call.args[0]) + "), " + GenExpr(*call.args[1]) + ", " + GenExpr(*call.args[2]) +
                       ")";
            }
            return "QBX::DString::InStr(" + GenExpr(*call.args[0]) + ", " + GenExpr(*call.args[1]) + ")";
        }
        if (call.builtinId == BuiltinId::InstrRev && call.args.size() >= 2) {
            if (call.args.size() >= 3) {
                return "QBX::DString::InStrRev(static_cast<int64_t>(" + GenExpr(*call.args[0]) + "), " + GenExpr(*call.args[1]) + ", " +
                       GenExpr(*call.args[2]) + ")";
            }
            return "QBX::DString::InStrRev(" + GenExpr(*call.args[0]) + ", " + GenExpr(*call.args[1]) + ")";
        }
        if (call.builtinId == BuiltinId::Val && !call.args.empty()) {
            std::string sExpr = GenExpr(*call.args[0]) + ".Data()";
            if (call.args.size() >= 2 && call.args[1] && call.args[1]->type && call.args[1]->type->IsNumeric()) {
                return "QBX::Math::Val<" + call.args[1]->type->CppTypeName() + ">(" + sExpr + ")";
            }
            return "QBX::Math::Val<double>(" + sExpr + ")";
        }
        if (call.builtinId == BuiltinId::Min && call.args.size() == 2) {
            return "QBX::Math::Min(" + GenExpr(*call.args[0]) + ", " + GenExpr(*call.args[1]) + ")";
        }
        if (call.builtinId == BuiltinId::Max && call.args.size() == 2) {
            return "QBX::Math::Max(" + GenExpr(*call.args[0]) + ", " + GenExpr(*call.args[1]) + ")";
        }
        if (call.builtinId == BuiltinId::Clamp && call.args.size() == 3) {
            return "QBX::Math::Clamp(" + GenExpr(*call.args[0]) + ", " + GenExpr(*call.args[1]) + ", " + GenExpr(*call.args[2]) + ")";
        }
        if (call.builtinId == BuiltinId::Fullscreen) {
            return "static_cast<int32_t>(QBX::Window::GetFullscreen())";
        }
        if (call.builtinId == BuiltinId::Smooth) {
            return "static_cast<int32_t>(QBX::Window::GetFullscreenSmooth())";
        }
        if (call.builtinId == BuiltinId::Eof && !call.args.empty()) {
            return "static_cast<int32_t>(QBX::IO::Eof(static_cast<int64_t>(" + GenExpr(*call.args[0]) + ")))";
        }
        if (call.builtinId == BuiltinId::Seek && !call.args.empty()) {
            return "QBX::IO::Seek(static_cast<int64_t>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::IoctlDollar && !call.args.empty() && call.args[0]) {
            return "QBX::IO::IoctlString(static_cast<int64_t>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::FileAttr && call.args.size() == 2 && call.args[0] && call.args[1]) {
            return "QBX::IO::FileAttr(static_cast<int64_t>(" + GenExpr(*call.args[0]) + "), static_cast<int64_t>(" + GenExpr(*call.args[1]) + "))";
        }
        if (call.builtinId == BuiltinId::LTrim && !call.args.empty()) {
            return "QBX::DString::LTrim(" + GenExpr(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::RTrim && !call.args.empty()) {
            return "QBX::DString::RTrim(" + GenExpr(*call.args[0]) + ")";
        }
        // Numeric type conversion builtins
        if (call.builtinId == BuiltinId::CInt && !call.args.empty()) {
            return "QBX::Math::CInt(static_cast<double>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::CLng && !call.args.empty()) {
            return "QBX::Math::CLng(static_cast<double>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::CSng && !call.args.empty()) {
            return "QBX::Math::CSng(static_cast<double>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::CDbl && !call.args.empty()) {
            return "QBX::Math::CDbl(static_cast<double>(" + GenExpr(*call.args[0]) + "))";
        }

        // Mathematical builtins backed by QBX::Math
        if (call.builtinId == BuiltinId::Abs && !call.args.empty()) {
            return "QBX::Math::Abs(" + mathArg(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::Sgn && !call.args.empty()) {
            return "static_cast<" + mathResultType() + ">(QBX::Math::Sgn(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::Int && !call.args.empty()) {
            return "QBX::Math::Int(" + mathArg(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::Fix && !call.args.empty()) {
            return "QBX::Math::Fix(" + mathArg(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::Round && !call.args.empty()) {
            return "QBX::Math::Round(" + mathArg(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::Ceil && !call.args.empty()) {
            return "QBX::Math::Ceil(" + mathArg(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::Clamp && call.args.size() >= 3) {
            return "QBX::Math::Clamp(" + mathArg(*call.args[0]) + ", " + mathArg(*call.args[1]) + ", " + mathArg(*call.args[2]) + ")";
        }

        if (call.builtinId == BuiltinId::Sin && !call.args.empty()) {
            return "QBX::Math::Sin(" + mathArg(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::Cos && !call.args.empty()) {
            return "QBX::Math::Cos(" + mathArg(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::Cosh && !call.args.empty()) {
            return "QBX::Math::Cosh(" + mathArg(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::Tan && !call.args.empty()) {
            return "QBX::Math::Tan(" + mathArg(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::Atn && !call.args.empty()) {
            return "QBX::Math::Atn(" + mathArg(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::Log && !call.args.empty()) {
            return "QBX::Math::Log(" + mathArg(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::Exp && !call.args.empty()) {
            return "QBX::Math::Exp(" + mathArg(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::Sqrt && !call.args.empty()) {
            return "QBX::Math::Sqrt(" + mathArg(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::Pi) {
            if (call.args.empty()) {
                return "QBX::Math::Pi<" + mathResultType() + ">()";
            }
            return "QBX::Math::Pi(" + mathArg(*call.args[0]) + ")";
        }

        if (call.builtinId == BuiltinId::ACos && !call.args.empty()) {
            return "QBX::Math::ACos(" + mathArg(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::ACosh && !call.args.empty()) {
            return "QBX::Math::ACosh(" + mathArg(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::ASinh && !call.args.empty()) {
            return "QBX::Math::ASinh(" + mathArg(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::ATanh && !call.args.empty()) {
            return "QBX::Math::ATanh(" + mathArg(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::ASin && !call.args.empty()) {
            return "QBX::Math::ASin(" + mathArg(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::ArcSec && !call.args.empty()) {
            return "QBX::Math::ArcSec(" + mathArg(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::ArcCot && !call.args.empty()) {
            return "QBX::Math::ArcCot(" + mathArg(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::ArcCsc && !call.args.empty()) {
            return "QBX::Math::ArcCsc(" + mathArg(*call.args[0]) + ")";
        }

        if (call.builtinId == BuiltinId::Sec && !call.args.empty()) {
            return "QBX::Math::Sec(" + mathArg(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::Csc && !call.args.empty()) {
            return "QBX::Math::Csc(" + mathArg(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::Cot && !call.args.empty()) {
            return "QBX::Math::Cot(" + mathArg(*call.args[0]) + ")";
        }

        if (call.builtinId == BuiltinId::Sech && !call.args.empty()) {
            return "QBX::Math::Sech(" + mathArg(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::Sinh && !call.args.empty()) {
            return "QBX::Math::Sinh(" + mathArg(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::Tanh && !call.args.empty()) {
            return "QBX::Math::Tanh(" + mathArg(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::Csch && !call.args.empty()) {
            return "QBX::Math::Csch(" + mathArg(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::Coth && !call.args.empty()) {
            return "QBX::Math::Coth(" + mathArg(*call.args[0]) + ")";
        }

        if (call.builtinId == BuiltinId::D2R && !call.args.empty()) {
            return "QBX::Math::DegreesToRadians(" + mathArg(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::D2G && !call.args.empty()) {
            return "QBX::Math::DegreesToGradians(" + mathArg(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::R2D && !call.args.empty()) {
            return "QBX::Math::RadiansToDegrees(" + mathArg(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::R2G && !call.args.empty()) {
            return "QBX::Math::RadiansToGradians(" + mathArg(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::G2D && !call.args.empty()) {
            return "QBX::Math::GradiansToDegrees(" + mathArg(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::G2R && !call.args.empty()) {
            return "QBX::Math::GradiansToRadians(" + mathArg(*call.args[0]) + ")";
        }

        if (call.builtinId == BuiltinId::MkString && call.args.size() == 2) {
            if (auto *typeLit = dynamic_cast<const TypeLiteralExpr *>(call.args[0].get())) {
                const TypeRef &type = typeLit->typeValue;
                const std::string typeName = type.CppTypeName();
                const std::string sizeExpr = BasicTypeSizeExpr(type);
                const std::string valueExpr = "static_cast<" + typeName + ">(" + GenExpr(*call.args[1]) + ")";
                return "QBX::String::Mk(" + valueExpr + ", " + sizeExpr + ")";
            }
        }

        if (call.builtinId == BuiltinId::Cv && call.args.size() == 2) {
            if (auto *typeLit = dynamic_cast<const TypeLiteralExpr *>(call.args[0].get())) {
                const TypeRef &type = typeLit->typeValue;
                const std::string typeName = type.CppTypeName();
                const std::string sizeExpr = BasicTypeSizeExpr(type);
                const std::string strExpr = GenExpr(*call.args[1]);
                if (type.kind == TypeRef::Kind::Bit || type.kind == TypeRef::Kind::UnsignedBit) {
                    const std::string rawType = (type.kind == TypeRef::Kind::Bit) ? "int64_t" : "uint64_t";
                    return "QBX::String::CvBit<" + typeName + ", " + rawType + ">(" + strExpr + ", " + sizeExpr + ")";
                }
                return "QBX::String::Cv<" + typeName + ">(" + strExpr + ", " + sizeExpr + ")";
            }
        }

        if (call.builtinId == BuiltinId::Atan2 && call.args.size() >= 2) {
            return "QBX::Math::Atan2(" + mathArg(*call.args[0]) + ", " + mathArg(*call.args[1]) + ")";
        }
        if (call.builtinId == BuiltinId::Hypot && call.args.size() >= 2) {
            return "QBX::Math::Hypot(" + mathArg(*call.args[0]) + ", " + mathArg(*call.args[1]) + ")";
        }

        if (call.builtinId == BuiltinId::Command) {
            return "QBX::System::CommandArg(" + GenExpr(*call.args[0]) + ")";
        }
        if (call.builtinId == BuiltinId::DirExists || call.builtinId == BuiltinId::FileExists) {
            return "static_cast<int16_t>(0)";
        }
        if (call.builtinId == BuiltinId::ErrorMessage) {
            if (call.args.empty()) {
                return "QBX::Error::Message()";
            }
            return "QBX::Error::Message(static_cast<QBX::Error::Code>(" + GenExpr(*call.args[0]) + "))";
        }
        if (call.builtinId == BuiltinId::Exit) {
            return "static_cast<int64_t>(QBX::System::Exit())";
        }
        if (call.builtinId == BuiltinId::Err) {
            return "QBX::Error::Number()";
        }
        if (call.builtinId == BuiltinId::Erl) {
            return "QBX::Error::Line()";
        }
        if (call.builtinId == BuiltinId::ErrorLine) {
            return "QBX::Error::Line()";
        }
        if (call.builtinId == BuiltinId::InclErrorLine) {
            return "QBX::Error::IncludedLine()";
        }
        if (call.builtinId == BuiltinId::InclErrorFile) {
            return "QBX::Error::IncludedFile()";
        }
        if (call.builtinId == BuiltinId::ErrorFile) {
            return "QBX::Error::File()";
        }

        if (call.builtinId == BuiltinId::Peek && !call.args.empty()) {
            return "static_cast<int16_t>(QBX::Memory::Peek(static_cast<uintptr_t>(" + GenExpr(*call.args[0]) + ")))";
        }

        if (call.builtinId == BuiltinId::FreeFile) {
            return "QBX::FileSystem::FreeFile()";
        }

        if (call.builtinId == BuiltinId::Fre && !call.args.empty() && call.args[0]) {
            std::string argExpr = GenExpr(*call.args[0]);
            if (call.args[0]->type && call.args[0]->type->IsString()) {
                return "QBX::System::Fre(" + argExpr + ")";
            }
            return "QBX::System::Fre(static_cast<double>(" + argExpr + "))";
        }

        if (call.builtinId == BuiltinId::Lpos) {
            std::string arg = (!call.args.empty() && call.args[0]) ? GenExpr(*call.args[0]) : "1";
            return "static_cast<int32_t>(QBX::Console::Lpos(static_cast<int32_t>(" + arg + ")))";
        }

        if (call.builtinId == BuiltinId::Csrlin) {
            return "static_cast<int32_t>(QBX::Console::CursorRow())";
        }

        if (call.builtinId == BuiltinId::Pos) {
            std::string evalArg;
            if (!call.args.empty() && call.args[0]) {
                evalArg = "static_cast<void>(" + GenExpr(*call.args[0]) + "); ";
            }
            return "([&]() -> int32_t { " + evalArg + "return static_cast<int32_t>(QBX::Console::CursorCol()); }())";
        }

        if (call.builtinId == BuiltinId::Pen) {
            std::string evalArg;
            if (!call.args.empty() && call.args[0]) {
                evalArg = "static_cast<void>(" + GenExpr(*call.args[0]) + "); ";
            }
            return "([&]() -> int32_t { " + evalArg + "QBX::Error::Raise(QBX::Error::Code::FeatureRemoved); return 0; }())";
        }

        if (call.builtinId == BuiltinId::Inp) {
            std::string evalArg;
            if (!call.args.empty() && call.args[0]) {
                evalArg = "static_cast<void>(" + GenExpr(*call.args[0]) + "); ";
            }
            return "([&]() -> int16_t { " + evalArg + "QBX::Error::Raise(QBX::Error::Code::FeatureRemoved); return 0; }())";
        }

        if (auto localArrayType = FindLocalArrayType(call.name)) {
            return GenArrayIndex(call.name, call.args, localArrayType.get());
        }

        Symbol *arrSymbol = symbols.Lookup(call.name, SymbolKind::Array);
        if (!arrSymbol && symbols.RootScope()) {
            arrSymbol = symbols.RootScope()->LookupLocal(call.name, SymbolKind::Array);
        }
        if (arrSymbol) {
            return GenArrayIndex(call.name, call.args);
        }

        Symbol *procSymbol = symbols.LookupSubOrFunction(call.name);
        if (!procSymbol) {
            if (call.type && call.type->IsString()) {
                return "QBX::DString(\"\")";
            }
            return "static_cast<int64_t>(0)";
        }

        if (procSymbol->kind == SymbolKind::Function) {
            return BuildUserCallExpr(call.name, call.args, procSymbol, call.location);
        }

        if (call.type && call.type->IsString()) {
            return "QBX::DString(\"\")";
        }
        return "static_cast<int64_t>(0)";
    }

    inline std::string CodeGenerator::GenIndex(const IndexExpr &idx) {
        if (idx.isDottedCall) {
            // An expression like JPEG.Y(R, G, B) was parsed as an IndexExpr around a
            // MemberExpr because of the surrounding parentheses. Generate it as a function call.
            CallExpr call;
            call.location = idx.location;
            call.name = idx.dottedCallName;
            call.type = idx.type;
            call.args = std::move(const_cast<std::vector<ExprPtr> &>(idx.indices));
            return GenCall(call);
        }

        if (!idx.object) {
            return GenArrayIndex(idx.name, idx.indices);
        }

        if (idx.indices.empty()) {
            return GenExpr(*idx.object);
        }

        const TypeRef *arrayType = idx.object->type.get();
        if (arrayType && arrayType->IsFixedArray()) {
            return GenFixedArrayIndex(GenExpr(*idx.object), *arrayType, idx.indices);
        }

        if (arrayType && arrayType->IsArray()) {
            return GenArrayIndexExpr(GenExpr(*idx.object), *arrayType, idx.indices);
        }

        // Fallback for non-array indexed objects.
        return GenExpr(*idx.object) + "[static_cast<std::size_t>(" + GenExpr(*idx.indices[0]) + ")]";
    }

    inline std::string CodeGenerator::GenArrayIndexExpr(const std::string &arrExpr, const TypeRef &arrayType, const std::vector<ExprPtr> &indices) {
        (void)arrayType;
        const std::size_t ndim = indices.size();
        if (ndim == 0) {
            return arrExpr;
        }

        auto lowerExpr = [&](std::size_t d) -> std::string {
            const std::string dd = std::to_string(d);
            return arrExpr + ".LowerBound(static_cast<std::size_t>(" + dd + "LL))";
        };
        auto sizeExpr = [&](std::size_t d) -> std::string {
            const std::string dd = std::to_string(d);
            return arrExpr + ".Size(static_cast<std::size_t>(" + dd + "LL))";
        };

        if (ndim == 1) {
            std::string idxStr = "static_cast<int64_t>(" + GenExpr(*indices[0]) + ") - " + lowerExpr(0);
            return arrExpr + "[static_cast<std::size_t>(QBX::Array::BoundsCheck(" + idxStr + ", " + sizeExpr(0) + "))]";
        }

        std::string flat;
        for (std::size_t k = 0; k < ndim; ++k) {
            std::string dimExpr = "QBX::Array::BoundsCheck(static_cast<int64_t>(" + GenExpr(*indices[k]) + ") - " + lowerExpr(k) + ", " + sizeExpr(k) + ")";
            std::string stride;
            for (std::size_t j = k + 1; j < ndim; ++j) {
                std::string s = sizeExpr(j);
                stride = stride.empty() ? s : ("(" + stride + " * " + s + ")");
            }
            std::string term = stride.empty() ? ("(" + dimExpr + ")") : ("(" + dimExpr + ") * " + stride);
            flat = flat.empty() ? term : ("(" + flat + " + " + term + ")");
        }
        return arrExpr + "[static_cast<std::size_t>(" + flat + ")]";
    }

    inline std::string CodeGenerator::GenArrayIndex(const std::string &name, const std::vector<ExprPtr> &indices, const TypeRef *knownType) {
        std::shared_ptr<TypeRef> localArrayType;
        if (!knownType) {
            localArrayType = FindLocalArrayType(name);
            if (localArrayType) {
                knownType = localArrayType.get();
            }
        }
        const Symbol *symbol = knownType ? nullptr : symbols.Lookup(name, SymbolKind::Array);
        if (!symbol && !knownType && symbols.RootScope()) {
            symbol = symbols.RootScope()->LookupLocal(name, SymbolKind::Array);
        }
        const TypeRef &arrayType = knownType ? *knownType : ((symbol && symbol->type) ? *symbol->type : *BuiltinType::Single());
        std::string arrVar = MangleVar(name, arrayType);
        if (symbol && !symbol->commonBlock.empty()) {
            arrVar = "COMMON_" + QBX::String::ToUpperIdentifier(symbol->commonBlock) + "::" + arrVar;
        }

        if (indices.empty()) {
            return arrVar;
        }

        if (arrayType.IsFixedArray()) {
            return GenFixedArrayIndex(arrVar, arrayType, indices);
        }

        return GenArrayIndexExpr(arrVar, arrayType, indices);
    }

    inline std::string CodeGenerator::GenMember(const MemberExpr &mem) {
        if (auto *baseVar = dynamic_cast<const VariableExpr *>(mem.object.get())) {
            std::string upper = QBX::String::ToUpper(baseVar->name);
            if (const EnumInfo *enumInfo = types.FindEnum(upper)) {
                if (const EnumMemberInfo *mInfo = enumInfo->FindMember(mem.member)) {
                    return "ENUM_" + QBX::String::ToUpperIdentifier(enumInfo->name) + "::" + MangleEnumMember(mInfo->name);
                }
                return "ENUM_" + QBX::String::ToUpperIdentifier(enumInfo->name) + "::" + MangleEnumMember(mem.member);
            }
        }
        std::string fullName = "." + mem.member;
        const Expr *curr = mem.object.get();
        while (auto *m = dynamic_cast<const MemberExpr *>(curr)) {
            fullName = "." + m->member + fullName;
            curr = m->object.get();
        }
        if (auto *baseVar = dynamic_cast<const VariableExpr *>(curr)) {
            fullName = baseVar->name + fullName;
            std::string upper = QBX::String::ToUpper(fullName);
            if (!functionStack.empty()) {
                const FunctionDefStmt &currentFn = *functionStack.back();
                std::string currentUpper = QBX::String::ToUpper(currentFn.name);
                if (currentUpper == upper) {
                    return MangleVar(currentFn.name, currentFn.returnType);
                }
            }
            if (Symbol *sym = symbols.Lookup(upper, SymbolKind::Variable)) {
                const TypeRef &type = sym->type ? *sym->type : *BuiltinType::Single();
                return MangleVar(fullName, type);
            }
            if (Symbol *sym = symbols.Lookup(upper, SymbolKind::Array)) {
                const TypeRef &type = sym->type ? *sym->type : *BuiltinType::Single();
                return MangleVar(fullName, type);
            }
        }
        // Only mangle the field name when the object is a user-defined BASIC TYPE.
        // Runtime-internal structs (e.g. QBX::type_mem_block for _MEM) have exact C++
        // member names defined in runtime headers and must not be prefixed.
        const bool isUserTypeMember = mem.object && mem.object->type && mem.object->type->IsUserType();
        return GenExpr(*mem.object) + "." + (isUserTypeMember ? MangleField(mem.member) : mem.member);
    }

    inline std::string CodeGenerator::GenCast(const CastExpr &cast) {
        return "QBX::Math::Cast<" + cast.targetType.CppTypeName() + ">(" + GenExpr(*cast.inner) + ")";
    }

    inline std::string CodeGenerator::GenCoordinate(const Coordinate &coord, bool isX) {
        const Expr *field = isX ? coord.x.get() : coord.y.get();
        if (field == nullptr) {
            return isX ? "QBX::Graphics::GetCursorX()" : "QBX::Graphics::GetCursorY()";
        }
        std::string expr = "static_cast<float>(" + GenExpr(*field) + ")";
        if (coord.step) {
            std::string cursor = isX ? "QBX::Graphics::GetCursorX()" : "QBX::Graphics::GetCursorY()";
            return "(" + cursor + " + " + expr + ")";
        }
        return expr;
    }

    inline bool CodeGenerator::IsArrayReference(const Expr &expr) const {
        auto checkName = [&](const std::string &name) {
            std::string canonical = CanonicalSymbolName(name);
            for (const auto &info : functionLocalVariables) {
                if (info.baseName == canonical && info.typeRef && info.typeRef->IsArray()) {
                    return true;
                }
            }
            const Symbol *sym = symbols.Lookup(name, SymbolKind::Array);
            if (sym && sym->type && sym->type->IsArray()) {
                return true;
            }
            return false;
        };

        if (const auto *varExpr = dynamic_cast<const VariableExpr *>(&expr)) {
            if (varExpr->type && varExpr->type->IsArray()) {
                return true;
            }
            if (checkName(varExpr->name))
                return true;
        } else if (const auto *callExpr = dynamic_cast<const CallExpr *>(&expr)) {
            if (callExpr->args.empty()) {
                if (checkName(callExpr->name))
                    return true;
            }
        }
        return false;
    }

    inline Symbol *CodeGenerator::FindVariableOrConstSymbol(std::string_view name) const {
        Symbol *symbol = symbols.Lookup(name);
        if (!symbol && symbols.RootScope()) {
            symbol = symbols.RootScope()->LookupLocal(name);
        }
        if (symbol) {
            return symbol;
        }

        std::string baseName(StripTypeSuffix(name));
        if (baseName != name) {
            Symbol *baseSymbol = symbols.Lookup(baseName);
            if (!baseSymbol && symbols.RootScope()) {
                baseSymbol = symbols.RootScope()->LookupLocal(baseName);
            }
            if (baseSymbol && baseSymbol->type) {
                TypeRef suffixType = TypeRefValueFromSuffix(name);
                if (baseSymbol->type->kind == suffixType.kind) {
                    return baseSymbol;
                }
                if (baseSymbol->type->IsArray() && baseSymbol->type->elementType && baseSymbol->type->elementType->kind == suffixType.kind) {
                    return baseSymbol;
                }
            }
        }

        for (std::string_view suffix : kQbLookupSuffixes) {
            std::string candidate = baseName + std::string(suffix);
            Symbol *candidateSymbol = symbols.Lookup(candidate);
            if (!candidateSymbol && symbols.RootScope()) {
                candidateSymbol = symbols.RootScope()->LookupLocal(candidate);
            }
            if (candidateSymbol) {
                if (candidateSymbol->kind == SymbolKind::Constant || candidateSymbol->kind == SymbolKind::Function ||
                    candidateSymbol->kind == SymbolKind::Sub) {
                    return candidateSymbol;
                }
                TypeRef suffixType = TypeRefValueFromSuffix(candidate);
                TypeRef expectedType = TypeRefValueFromSuffix(name);
                if (expectedType.kind == TypeRef::Kind::Unknown || suffixType.kind == expectedType.kind) {
                    return candidateSymbol;
                }
            }
        }

        return nullptr;
    }

    inline bool CodeGenerator::IsAssignableExpr(const Expr &expr) const {
        // A parenthesized expression is a value, not a modifiable lvalue.
        if (expr.parenthesized) {
            return false;
        }

        if (auto *var = dynamic_cast<const VariableExpr *>(&expr)) {
            // A bare zero-argument built-in (_CWD$, _CLIPBOARD$) is a value, not an lvalue.
            if (var->builtinId != BuiltinId::None) {
                return false;
            }
            if (!ResolveConstInlineValue(var->name).empty()) {
                return false;
            }
            if (Symbol *symbol = FindVariableOrConstSymbol(var->name)) {
                if (symbol->kind == SymbolKind::Constant || symbol->isConst) {
                    return false;
                }
                if (symbol->kind == SymbolKind::Function) {
                    if (functionStack.empty()) {
                        return false;
                    }
                    const FunctionDefStmt &currentFn = *functionStack.back();
                    return QBX::String::ToUpper(currentFn.name) == QBX::String::ToUpper(var->name);
                }
                if (symbol->kind == SymbolKind::Sub) {
                    return false;
                }
                return true;
            }
            if (symbols.Lookup(var->name, SymbolKind::Constant)) {
                return false;
            }
            if (symbols.Lookup(var->name, SymbolKind::Variable)) {
                return true;
            }
            if (var->builtinId == BuiltinId::MouseInput || var->builtinId == BuiltinId::MouseX || var->builtinId == BuiltinId::MouseY ||
                var->builtinId == BuiltinId::MouseHidden || var->builtinId == BuiltinId::MouseMovementX || var->builtinId == BuiltinId::MouseMovementY ||
                var->builtinId == BuiltinId::MouseWheel || var->builtinId == BuiltinId::MouseDisabled || var->builtinId == BuiltinId::KeyHit ||
                var->builtinId == BuiltinId::FontHeight || var->builtinId == BuiltinId::CapsLock || var->builtinId == BuiltinId::NumLock ||
                var->builtinId == BuiltinId::ScrollLock || var->builtinId == BuiltinId::FontWidth || var->builtinId == BuiltinId::Resize ||
                var->builtinId == BuiltinId::ResizeWidth || var->builtinId == BuiltinId::ResizeHeight || var->builtinId == BuiltinId::Rnd ||
                var->builtinId == BuiltinId::Files || var->builtinId == BuiltinId::FreeFile || var->builtinId == BuiltinId::Err ||
                var->builtinId == BuiltinId::Erl || var->builtinId == BuiltinId::ErrorLine || var->builtinId == BuiltinId::InclErrorLine ||
                var->builtinId == BuiltinId::InclErrorFile || var->builtinId == BuiltinId::ErrorFile || var->builtinId == BuiltinId::ErrorMessage ||
                var->builtinId == BuiltinId::Timer || var->builtinId == BuiltinId::Time || var->builtinId == BuiltinId::Date ||
                var->builtinId == BuiltinId::Uptime || var->builtinId == BuiltinId::EnvironCount || var->builtinId == BuiltinId::TotalDroppedFiles ||
                var->builtinId == BuiltinId::DroppedFile || var->builtinId == BuiltinId::Width || var->builtinId == BuiltinId::Height ||
                var->builtinId == BuiltinId::PixelSize || var->builtinId == BuiltinId::Cwd || var->builtinId == BuiltinId::StartDir ||
                var->builtinId == BuiltinId::OperatingSystem || var->builtinId == BuiltinId::ScreenX || var->builtinId == BuiltinId::ScreenY ||
                var->builtinId == BuiltinId::ScreenExists || var->builtinId == BuiltinId::ScreenIcon || var->builtinId == BuiltinId::DesktopWidth ||
                var->builtinId == BuiltinId::DesktopHeight || var->builtinId == BuiltinId::DesktopRefreshRate || var->builtinId == BuiltinId::WindowHandle ||
                var->builtinId == BuiltinId::WindowHasFocus || var->builtinId == BuiltinId::TitleDollar || var->builtinId == BuiltinId::Console ||
                var->builtinId == BuiltinId::PrintMode || var->builtinId == BuiltinId::Command || var->builtinId == BuiltinId::Csrlin) {
                return false;
            }
            return true;
        }

        if (dynamic_cast<const IndexExpr *>(&expr)) {
            return true;
        }

        if (auto *mem = dynamic_cast<const MemberExpr *>(&expr)) {
            if (auto *baseVar = dynamic_cast<const VariableExpr *>(mem->object.get())) {
                std::string baseUpper = QBX::String::ToUpper(baseVar->name);
                if (types.FindEnum(baseUpper)) {
                    return false;
                }
            }
            return true;
        }

        if (auto *call = dynamic_cast<const CallExpr *>(&expr)) {
            if (symbols.Lookup(call->name, SymbolKind::Array)) {
                return true;
            }
            if (Symbol *symbol = symbols.LookupSubOrFunction(call->name)) {
                return symbol->kind == SymbolKind::Function && symbol->returnByRef;
            }
        }
        return false;
    }

    inline bool CodeGenerator::IsConstExpression(const Expr &expr) const {
        if (expr.parenthesized) {
            return false;
        }

        if (auto *var = dynamic_cast<const VariableExpr *>(&expr)) {
            if (!ResolveConstInlineValue(var->name).empty()) {
                return true;
            }
            Symbol *symbol = FindVariableOrConstSymbol(var->name);
            return symbol && (symbol->isConst || symbol->kind == SymbolKind::Constant);
        }

        if (auto *idx = dynamic_cast<const IndexExpr *>(&expr)) {
            if (idx->object) {
                return IsConstExpression(*idx->object);
            }
            Symbol *symbol = symbols.Lookup(idx->name, SymbolKind::Array);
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
            Symbol *symbol = symbols.Lookup(call->name, SymbolKind::Array);
            if (symbol) {
                return symbol->isConst;
            }
        }

        return false;
    }

    inline std::string CodeGenerator::CanonicalConstName(std::string_view name) {
        std::string out = QBX::String::ToUpper(name);
        return out;
    }

    inline std::string CodeGenerator::ResolveConstInlineValue(std::string_view name) const {
        auto lookup = [&](std::string_view key) -> std::string {
            std::string canonical = CanonicalConstName(key);
            for (auto it = constInlineScopes.rbegin(); it != constInlineScopes.rend(); ++it) {
                auto found = it->find(canonical);
                if (found != it->end()) {
                    return found->second;
                }
            }
            return {};
        };

        if (std::string direct = lookup(name); !direct.empty()) {
            return direct;
        }

        std::string base(StripTypeSuffix(name));

        if (std::string found = lookup(base); !found.empty()) {
            return found;
        }

        for (std::string_view suffix : kQbLookupSuffixes) {
            std::string candidate = base + std::string(suffix);
            if (std::string found = lookup(candidate); !found.empty()) {
                return found;
            }
        }

        return {};
    }

    inline std::string CodeGenerator::VarTypePrefix(const TypeRef &type) const {
        if (type.kind == TypeRef::Kind::Array) {
            if (type.elementType) {
                return VarTypePrefix(*type.elementType) + "_ARRAY";
            }
            return "ARRAY";
        }

        switch (type.kind) {
        case TypeRef::Kind::Integer:
            return "INT16";
        case TypeRef::Kind::Long:
            return "INT32";
        case TypeRef::Kind::Integer64:
            return "INT64";
        case TypeRef::Kind::Single:
            return "FLOAT32";
        case TypeRef::Kind::Double:
            return "FLOAT64";
        case TypeRef::Kind::Float:
            return "FLOAT80";
        case TypeRef::Kind::String:
            return KeywordName(TokenKind::KwString);
        case TypeRef::Kind::FixedString:
            return "FSTRING";
        case TypeRef::Kind::Byte:
            return "INT8";
        case TypeRef::Kind::UnsignedByte:
            return "UINT8";
        case TypeRef::Kind::UnsignedInteger:
            return "UINT16";
        case TypeRef::Kind::UnsignedLong:
            return "UINT32";
        case TypeRef::Kind::UnsignedInteger64:
            return "UINT64";
        case TypeRef::Kind::Offset:
            return std::string(Keyword::K_OFFSET);
        case TypeRef::Kind::UnsignedOffset:
            return "UOFFSET";
        case TypeRef::Kind::Bit:
            return type.IsUnsigned() ? "UBIT" : "SBIT";
        case TypeRef::Kind::UnsignedBit:
            return "UBIT";
        case TypeRef::Kind::Mem:
            return "MEM";
        case TypeRef::Kind::UserType:
            return KeywordName(TokenKind::KwType);
        case TypeRef::Kind::Enum:
            if (type.elementType) {
                return VarTypePrefix(*type.elementType);
            }
            return "INT32";
        case TypeRef::Kind::Any:
            return "ANY";
        default:
            return "UNKNOWN";
        }
    }

    inline std::string CodeGenerator::MangleVar(std::string_view name, const TypeRef &type, const std::string &commonBlock) const {
        std::string prefix = VarTypePrefix(type);
        std::string mangled = "VAR_" + prefix + "_" + QBX::String::ToUpperIdentifier(name);
        if (!commonBlock.empty()) {
            return "COMMON_" + QBX::String::ToUpperIdentifier(commonBlock) + "::" + mangled;
        }
        return mangled;
    }

    inline std::string CodeGenerator::MangleSub(std::string_view name) const {
        return "SUB_" + QBX::String::ToUpperIdentifier(name);
    }

    inline std::string CodeGenerator::MangleFunction(std::string_view name, const TypeRef &returnType) const {
        std::string cleanName = QBX::String::ToUpperIdentifier(name);
        std::string prefix = "FUNC";
        if (returnType.kind != TypeRef::Kind::Unknown) {
            prefix += "_" + VarTypePrefix(returnType);
        }
        return prefix + "_" + cleanName;
    }

    inline std::string CodeGenerator::EscapeCppStringLiteral(std::string_view text) {
        std::string escaped;
        escaped.reserve(text.size() * 2);
        for (char ch : text) {
            unsigned char uch = static_cast<unsigned char>(ch);
            if (uch == '\\' || uch == '"') {
                escaped.push_back('\\');
                escaped.push_back(static_cast<char>(uch));
            } else if (uch >= 32 && uch < 127) {
                escaped.push_back(static_cast<char>(uch));
            } else {
                escaped.push_back('\\');
                escaped.push_back(static_cast<char>('0' + ((uch >> 6) & 7)));
                escaped.push_back(static_cast<char>('0' + ((uch >> 3) & 7)));
                escaped.push_back(static_cast<char>('0' + (uch & 7)));
            }
        }
        return escaped;
    }

    inline std::string CodeGenerator::MangleLabel(std::string_view name) const {
        return "LABEL_" + QBX::String::ToUpperIdentifier(name);
    }

    inline std::string CodeGenerator::MangleType(std::string_view name) const {
        return "TYPE_" + QBX::String::ToUpperIdentifier(name);
    }

    inline std::string CodeGenerator::MangleField(std::string_view name) {
        return "mbr_" + QBX::String::ToUpperIdentifier(name);
    }

    inline std::string CodeGenerator::MangleEnumMember(std::string_view name) {
        return "val_" + QBX::String::ToUpperIdentifier(name);
    }

    inline std::string CodeGenerator::EmitParamType(const TypeRef &type, bool isArray, bool byVal, bool isConst) const {
        if (isArray) {
            const TypeRef &elemType = (type.IsArray() && type.elementType) ? *type.elementType : type;
            if (elemType.kind == TypeRef::Kind::Any) {
                return (isConst ? "const void* " : "void* ");
            }
            return "QBX::ArrayView<" + (isConst ? std::string("const ") : std::string{}) + elemType.CppTypeName() + ">& ";
        }
        if (type.kind == TypeRef::Kind::Any) {
            return (isConst ? std::string("const void* ") : std::string("void* "));
        }
        return (isConst ? std::string("const ") : std::string{}) + type.CppTypeName() + (byVal ? " " : "& ");
    }

    inline std::string CodeGenerator::ByRefTempType(const TypeRef &type, bool isArray, bool isConst) const {
        if (isArray) {
            const TypeRef &elemType = (type.IsArray() && type.elementType) ? *type.elementType : type;
            if (elemType.kind == TypeRef::Kind::Any) {
                return (isConst ? "const void*" : "void*");
            }
            return "QBX::ArrayView<" + (isConst ? std::string("const ") : std::string{}) + elemType.CppTypeName() + ">";
        }
        if (type.kind == TypeRef::Kind::Any) {
            return (isConst ? "const void*" : "void*");
        }
        return (isConst ? std::string("const ") : std::string{}) + type.CppTypeName();
    }

    inline bool CodeGenerator::RequiresByRefTemp(const ParamDecl &param, const Expr *arg) const {
        if (param.byVal || !arg) {
            return false;
        }

        if (param.type.kind == TypeRef::Kind::Any) {
            return false;
        }

        // A non-const BYREF parameter must receive a mutable lvalue. If the actual
        // argument is const, force a temporary copy that the callee can modify safely.
        if (!param.isConst && IsConstExpression(*arg)) {
            return true;
        }

        bool isAssignable = IsAssignableExpr(*arg);
        if (!isAssignable) {
            return true;
        }

        if (!arg->type || param.type.kind == TypeRef::Kind::Unknown) {
            return false;
        }

        // FString<N> -> DString conversion needs a temporary DString.
        if (param.type.IsString() && param.type.kind != TypeRef::Kind::FixedString && arg->type->kind == TypeRef::Kind::FixedString) {
            return true;
        }
        // float/long double -> double conversion needs a temporary.
        if (param.type.kind == TypeRef::Kind::Double && (arg->type->kind == TypeRef::Kind::Single || arg->type->kind == TypeRef::Kind::Float)) {
            return true;
        }
        // Other numeric/scalar type mismatches (e.g., Long passed to Integer BYREF).
        if (!param.type.IsArray() && !arg->type->IsArray() && !param.type.IsString() && !arg->type->IsString()) {
            if (QBX::String::TrimCopy(param.type.CppTypeName()) != QBX::String::TrimCopy(arg->type->CppTypeName())) {
                return true;
            }
        }

        return false;
    }

    inline std::string CodeGenerator::BuildCallArg(const ParamDecl &param, const Expr *arg, std::string &tempDecl, bool isExternal) {
        tempDecl.clear();

        if (!arg && param.defaultValue) {
            arg = param.defaultValue.get();
        }
        if (!arg) {
            return "";
        }

        if (param.type.kind == TypeRef::Kind::Any) {
            if (param.isArray || (arg && (IsArrayReference(*arg) || (arg->type && arg->type->IsArray())))) {
                return GenExternalArrayArg(*arg, param.isConst);
            }
            if (arg && arg->type && arg->type->IsString()) {
                bool argIsLvalue = IsAssignableExpr(*arg);
                if (argIsLvalue) {
                    std::string dataExpr = GenExpr(*arg) + ".Data()";
                    if (param.isConst) {
                        return "static_cast<const void*>(" + dataExpr + ")";
                    }
                    return "const_cast<void*>(static_cast<const void*>(" + dataExpr + "))";
                }
                std::string tempName = "__qbx_ext_str_" + std::to_string(++tempCounter);
                tempDecl = "QBX::DString " + tempName + " = " + GenExpr(*arg) + ";";
                if (param.isConst) {
                    return "static_cast<const void*>(" + tempName + ".Data())";
                }
                return "const_cast<void*>(static_cast<const void*>(" + tempName + ".Data()))";
            }
            if (arg && IsAssignableExpr(*arg)) {
                if (param.isConst) {
                    return "static_cast<const void*>(&(" + GenExpr(*arg) + "))";
                }
                return "const_cast<void*>(static_cast<const void*>(&(" + GenExpr(*arg) + ")))";
            }
            std::string tempName = "__qbc_any_tmp_" + std::to_string(++tempCounter);
            std::string tempType = (arg && arg->type) ? arg->type->CppTypeName() : "int32_t";
            tempDecl = tempType + " " + tempName + " = " + GenExpr(*arg) + ";";
            if (param.isConst) {
                return "static_cast<const void*>(&" + tempName + ")";
            }
            return "const_cast<void*>(static_cast<const void*>(&" + tempName + "))";
        }

        if (isExternal && param.type.IsString()) {
            bool argIsLvalue = IsAssignableExpr(*arg);
            bool argIsFixedString = arg->type && arg->type->kind == TypeRef::Kind::FixedString;
            bool paramIsFixedString = param.type.kind == TypeRef::Kind::FixedString;
            std::string argExpr = GenExpr(*arg);

            if (!param.byVal && argIsLvalue && argIsFixedString == paramIsFixedString) {
                // BYREF and the argument is a matching string lvalue: pass its buffer directly.
                return argExpr + ".Data()";
            }

            std::string tempName = "__qbx_ext_str_" + std::to_string(++tempCounter);

            if (paramIsFixedString) {
                int64_t fixedLen = param.type.fixedLength > 0 ? param.type.fixedLength : 1;
                tempDecl = "QBX::FString<" + std::to_string(fixedLen) + "> " + tempName + " = " + argExpr + ";";
                return tempName + ".Data()";
            }

            if (param.byVal) {
                // BYVAL STRING: a temporary std::string copy gives us a null-terminated,
                // writable buffer that the callee can freely modify without affecting
                // the original QBX64 string.
                tempDecl = "std::string " + tempName + " = std::string(static_cast<std::string_view>(" + argExpr + "));";
                return tempName + ".data()";
            }

            // Non-lvalue or type-mismatched BYREF STRING: make a temporary DString and
            // pass its data. Any modification by the callee is lost, which is the caller's
            // responsibility.
            tempDecl = "QBX::DString " + tempName + " = " + argExpr + ";";
            return tempName + ".Data()";
        }

        if (param.isArray) {
            if (isExternal) {
                return GenExternalArrayArg(*arg, param.isConst);
            }
            const TypeRef *leafType = LeafElementType(param.type);
            std::string elemType = leafType ? leafType->CppTypeName() : "int32_t";
            std::string viewType = "QBX::ArrayView<" + (param.isConst ? std::string("const ") : std::string{}) + elemType + ">";
            std::string tempName = "__qbc_arr_view_" + std::to_string(++tempCounter);
            tempDecl = viewType + " " + tempName + " = " + GenArrayViewExpr(*arg, param.isConst, param.type) + ";";
            return tempName;
        }

        if (RequiresByRefTemp(param, arg)) {
            TypeRef tempType = param.type;
            if (tempType.kind == TypeRef::Kind::Unknown) {
                tempType.kind = TypeRef::Kind::Single;
            }
            std::string tempName = "__qbc_byref_tmp_" + std::to_string(++tempCounter);
            std::string tempDeclType = ByRefTempType(tempType, false, param.isConst);
            std::string tempInit = GenExpr(*arg);
            tempDecl = tempDeclType + " " + tempName + " = " + tempInit + ";";
            return tempName;
        }

        return GenExpr(*arg);
    }

    inline std::string CodeGenerator::GenArrayViewExpr(const Expr &expr, bool isConst, const TypeRef &paramType) {
        const TypeRef *leafType = LeafElementType(paramType);
        std::string elemType = leafType ? leafType->CppTypeName() : "int32_t";
        std::string viewType = "QBX::ArrayView<" + (isConst ? std::string("const ") : std::string{}) + elemType + ">";

        const TypeRef *arrayType = expr.type ? expr.type.get() : nullptr;
        std::string base = GenExpr(expr);

        // Local arrays are not in the symbol table after semantic analysis pops SUB/FUNCTION
        // scopes, so resolve the array type from the collected local-variable table first.
        for (const auto &info : functionLocalVariables) {
            if (info.name == base && info.typeRef && info.typeRef->IsArray()) {
                arrayType = info.typeRef.get();
                break;
            }
        }

        if (auto *var = dynamic_cast<const VariableExpr *>(&expr)) {
            Symbol *sym = symbols.Lookup(var->name, SymbolKind::Array);
            if (sym && sym->type && sym->type->IsArray()) {
                arrayType = sym->type.get();
                base = MangleVar(var->name, *arrayType);
                if (!sym->commonBlock.empty()) {
                    base = "COMMON_" + QBX::String::ToUpperIdentifier(sym->commonBlock) + "::" + base;
                }
            }
        } else if (auto *call = dynamic_cast<const CallExpr *>(&expr)) {
            Symbol *sym = symbols.Lookup(call->name, SymbolKind::Array);
            if (sym && sym->type && sym->type->IsArray()) {
                arrayType = sym->type.get();
                base = MangleVar(call->name, *arrayType);
                if (!sym->commonBlock.empty()) {
                    base = "COMMON_" + QBX::String::ToUpperIdentifier(sym->commonBlock) + "::" + base;
                }
            }
        }

        if (!arrayType || !arrayType->IsArray() || !arrayType->elementType) {
            return viewType + "(" + base + ")";
        }

        if (arrayType->IsFixedArray()) {
            std::string ptr = FixedArrayDataPtrExpr(*arrayType, base);
            std::string lbInit;
            std::string szInit;
            for (const auto &dim : arrayType->dimensions) {
                if (!lbInit.empty()) {
                    lbInit += ", ";
                    szInit += ", ";
                }
                lbInit += std::to_string(dim.lower) + "LL";
                int64_t sz = dim.upper - dim.lower + 1;
                if (sz < 0) {
                    sz = 0;
                }
                szInit += std::to_string(sz) + "LL";
            }
            return viewType + "(" + ptr + ", {" + lbInit + "}, {" + szInit + "})";
        }

        return viewType + "(" + base + ")";
    }

    inline std::string CodeGenerator::GenArrayDataPtrExpr(const Expr &expr) {
        const TypeRef *arrayType = expr.type ? expr.type.get() : nullptr;
        std::string base = GenExpr(expr);

        if (auto *var = dynamic_cast<const VariableExpr *>(&expr)) {
            Symbol *sym = symbols.Lookup(var->name, SymbolKind::Array);
            if (sym && sym->type && sym->type->IsArray()) {
                arrayType = sym->type.get();
                base = MangleVar(var->name, *arrayType);
                if (!sym->commonBlock.empty()) {
                    base = "COMMON_" + QBX::String::ToUpperIdentifier(sym->commonBlock) + "::" + base;
                }
            }
        } else if (auto *call = dynamic_cast<const CallExpr *>(&expr)) {
            Symbol *sym = symbols.Lookup(call->name, SymbolKind::Array);
            if (sym && sym->type && sym->type->IsArray()) {
                arrayType = sym->type.get();
                base = MangleVar(call->name, *arrayType);
                if (!sym->commonBlock.empty()) {
                    base = "COMMON_" + QBX::String::ToUpperIdentifier(sym->commonBlock) + "::" + base;
                }
            }
        }

        if (!arrayType || !arrayType->IsArray() || !arrayType->elementType) {
            return base;
        }

        if (arrayType->IsFixedArray()) {
            return FixedArrayDataPtrExpr(*arrayType, base);
        }

        return base + ".data()";
    }

    inline std::string CodeGenerator::GenExternalArrayArg(const Expr &expr, bool isConst) {
        std::string ptr = GenArrayDataPtrExpr(expr);
        if (isConst) {
            return "reinterpret_cast<const void*>(" + ptr + ")";
        }
        return "reinterpret_cast<void*>(" + ptr + ")";
    }

    inline void CodeGenerator::GenGetPutArrayArg(const Expr &expr, bool isGet, std::string &ptrExpr, std::string &sizeExpr) {
        auto getArrayBase = [&](const std::string &name, const TypeRef *&arrayType, std::string &baseExpr) -> bool {
            std::string canonical = CanonicalSymbolName(name);
            // Local arrays are not present in the symbol table's current scope after
            // semantic analysis pops SUB/FUNCTION scopes, so consult the collected
            // local variable table first.
            for (const auto &info : functionLocalVariables) {
                if (info.baseName == canonical && info.typeRef && info.typeRef->IsArray()) {
                    arrayType = info.typeRef.get();
                    baseExpr = info.name;
                    return true;
                }
            }
            const Symbol *sym = symbols.Lookup(name, SymbolKind::Array);
            if (sym && sym->type && sym->type->IsArray()) {
                arrayType = sym->type.get();
                baseExpr = MangleVar(name, *arrayType);
                if (!sym->commonBlock.empty()) {
                    baseExpr = "COMMON_" + QBX::String::ToUpperIdentifier(sym->commonBlock) + "::" + baseExpr;
                }
                return true;
            }
            return false;
        };

        const TypeRef *arrayType = nullptr;
        std::string baseExpr;

        auto getDottedName = [](const Expr *e) -> std::string {
            if (auto *v = dynamic_cast<const VariableExpr *>(e))
                return v->name;
            std::string name;
            const Expr *curr = e;
            while (auto *m = dynamic_cast<const MemberExpr *>(curr)) {
                name = "." + m->member + name;
                curr = m->object.get();
            }
            if (auto *v = dynamic_cast<const VariableExpr *>(curr)) {
                return v->name + name;
            }
            return "";
        };

        std::string dottedName = getDottedName(&expr);
        if (!dottedName.empty()) {
            if (getArrayBase(dottedName, arrayType, baseExpr)) {
                const std::string elemType = arrayType->elementType ? arrayType->elementType->CppTypeName() : "int16_t";
                ptrExpr = "static_cast<" + std::string(isGet ? "" : "const ") + "void*>(" + baseExpr + ".data())";
                sizeExpr = "static_cast<int64_t>(sizeof(" + elemType + ") * " + baseExpr + ".size())";
                return;
            }
        }

        if (auto *call = dynamic_cast<const CallExpr *>(&expr)) {
            if (getArrayBase(call->name, arrayType, baseExpr)) {
                const std::string elemType = arrayType->elementType ? arrayType->elementType->CppTypeName() : "int16_t";
                const std::string elementExpr = GenExpr(expr);
                ptrExpr = "reinterpret_cast<" + std::string(isGet ? "" : "const ") + "void*>(&(" + elementExpr + "))";
                sizeExpr = "static_cast<int64_t>(reinterpret_cast<uint8_t*>(" + baseExpr + ".data() + " + baseExpr +
                           ".size()) - reinterpret_cast<uint8_t*>(&(" + elementExpr + ")))";
                return;
            }
        } else if (auto *idx = dynamic_cast<const IndexExpr *>(&expr)) {
            if (getArrayBase(idx->name, arrayType, baseExpr)) {
                const std::string elemType = arrayType->elementType ? arrayType->elementType->CppTypeName() : "int16_t";
                const std::string elementExpr = GenExpr(expr);
                ptrExpr = "reinterpret_cast<" + std::string(isGet ? "" : "const ") + "void*>(&(" + elementExpr + "))";
                sizeExpr = "static_cast<int64_t>(reinterpret_cast<uint8_t*>(" + baseExpr + ".data() + " + baseExpr +
                           ".size()) - reinterpret_cast<uint8_t*>(&(" + elementExpr + ")))";
                return;
            }
        }

        // Fallback: assume expr already yields an array object or pointer.
        ptrExpr = "reinterpret_cast<" + std::string(isGet ? "" : "const ") + "void*>(" + GenExpr(expr) + ")";
        sizeExpr = "static_cast<int64_t>(0)";
    }

    inline bool CodeGenerator::TryResolveLenTypeToken(std::string_view token, TypeRef &out) const {
        std::string upper = QBX::String::ToUpper(token);

        if (StripTypeSuffix(token) != token) {
            std::string strippedUpper = QBX::String::ToUpper(StripTypeSuffix(token));
            switch (KeywordFromName(strippedUpper)) {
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
            if (types.FindUserType(token)) {
                t.kind = TypeRef::Kind::UserType;
                t.userTypeName = std::string(token);
            } else if (types.FindUserType(upper)) {
                t.kind = TypeRef::Kind::UserType;
                t.userTypeName = upper;
            } else {
                return false;
            }
        }

        out = std::move(t);
        return true;
    }

    inline std::string CodeGenerator::DArrayInitExpr(const TypeRef &type) const {
        std::string lowerList;
        std::string sizeList;
        for (const TypeRef::Dimension &dim : type.dimensions) {
            if (!lowerList.empty()) {
                lowerList += ", ";
                sizeList += ", ";
            }
            lowerList += std::to_string(dim.lower) + "LL";
            int64_t size = dim.upper - dim.lower + 1;
            sizeList += std::to_string(size < 0 ? 0 : size) + "LL";
        }
        return type.CppTypeName() + "({" + lowerList + "}, {" + sizeList + "})";
    }

    inline std::string CodeGenerator::LenTypeSizeExpr(const TypeRef &type) const {
        if (type.kind == TypeRef::Kind::FixedString) {
            return "static_cast<int64_t>(" + std::to_string(type.fixedLength) + ")";
        }
        if (type.kind == TypeRef::Kind::UserType) {
            return "static_cast<int64_t>(sizeof(" + MangleType(type.userTypeName) + "))";
        }
        if (type.kind == TypeRef::Kind::Mem) {
            return "static_cast<int64_t>(sizeof(QBX::type_mem_block))";
        }
        return "static_cast<int64_t>(sizeof(" + type.CppTypeName() + "))";
    }

    inline std::string CodeGenerator::DefaultValueExpr(const TypeRef &type) {
        if (type.kind == TypeRef::Kind::Float) {
            return "static_cast<long double>(0)";
        }
        return type.CppTypeName() + "{}";
    }

    inline std::string CodeGenerator::BasicTypeSizeExpr(const TypeRef &type) const {
        switch (type.kind) {
        case TypeRef::Kind::Byte:
        case TypeRef::Kind::UnsignedByte:
            return "static_cast<int64_t>(1)";
        case TypeRef::Kind::Integer:
        case TypeRef::Kind::UnsignedInteger:
            return "static_cast<int64_t>(2)";
        case TypeRef::Kind::Long:
        case TypeRef::Kind::UnsignedLong:
        case TypeRef::Kind::Single:
            return "static_cast<int64_t>(4)";
        case TypeRef::Kind::Integer64:
        case TypeRef::Kind::UnsignedInteger64:
        case TypeRef::Kind::Offset:
        case TypeRef::Kind::UnsignedOffset:
        case TypeRef::Kind::Double:
            return "static_cast<int64_t>(8)";
        case TypeRef::Kind::Bit:
        case TypeRef::Kind::UnsignedBit: {
            uint32_t bits = type.fixedLength > 0 ? type.fixedLength : 1;
            return "static_cast<int64_t>(" + std::to_string((bits + 7) / 8) + ")";
        }
        case TypeRef::Kind::Float:
            return "static_cast<int64_t>(sizeof(long double))";
        case TypeRef::Kind::FixedString:
            return "static_cast<int64_t>(" + std::to_string(type.fixedLength) + ")";
        case TypeRef::Kind::Mem:
            return "static_cast<int64_t>(sizeof(QBX::type_mem_block))";
        case TypeRef::Kind::UserType: {
            // Return the *logical* UDT size: C++ sizeof() includes any offset slots
            // added to fixed arrays with non-zero lower bounds and alignment padding
            // for _ALIGNED types. Subtract the storage-vs-logical gap for each field
            // so LEN and _MEM report the user-visible byte count.
            const UserTypeInfo *info = types.FindUserType(type.userTypeName);
            if (!info || info->fields.empty()) {
                return "static_cast<int64_t>(sizeof(" + MangleType(type.userTypeName) + "))";
            }
            std::string adjustment = "static_cast<int64_t>(0)";
            for (const UserTypeField &field : info->fields) {
                const std::string fieldTypeName = field.type ? field.type->CppTypeName() : "int32_t";
                const std::string fieldStorage = "sizeof(" + fieldTypeName + ")";
                const std::string fieldLogical = field.type ? BasicTypeSizeExpr(*field.type) : "static_cast<int64_t>(0)";
                adjustment = "(" + adjustment + " + (" + fieldStorage + " - " + fieldLogical + "))";
            }
            return "static_cast<int64_t>(sizeof(" + MangleType(type.userTypeName) + ") - " + adjustment + ")";
        }
        case TypeRef::Kind::Array: {
            if (!type.elementType) {
                return "static_cast<int64_t>(0)";
            }
            if (!type.IsFixedArray()) {
                // Dynamic arrays stored inside UDTs (or as fields) are represented by
                // their descriptor, not their data.
                return "static_cast<int64_t>(sizeof(" + type.CppTypeName() + "))";
            }
            std::string countExpr = "static_cast<int64_t>(1)";
            for (const TypeRef::Dimension &dim : type.dimensions) {
                countExpr = "(" + countExpr + " * static_cast<int64_t>(" + std::to_string((dim.upper - dim.lower) + 1) + "))";
            }
            return "(" + countExpr + " * " + BasicTypeSizeExpr(*type.elementType) + ")";
        }
        default:
            return LenTypeSizeExpr(type);
        }
    }

    inline std::string CodeGenerator::GenTypedInitializerList(const InitializerListExpr &initList, const TypeRef *targetType, std::size_t dimIndex) {
        std::string result = "{";
        std::size_t outIdx = 0;

        auto appendElem = [&](const std::string &elemCode) {
            if (outIdx > 0) {
                result += ", ";
            }
            result += elemCode;
            ++outIdx;
        };

        if (targetType && targetType->IsArray()) {
            const bool padFirstDim = targetType->IsFixedArray() && dimIndex == 0 && targetType->dimensions.size() == 1 && targetType->dimensions[0].lower > 0;
            if (padFirstDim) {
                appendElem("{}");
            }
            for (const auto &elem : initList.elements) {
                if (!elem) {
                    appendElem("{}");
                } else if (auto *nested = dynamic_cast<const InitializerListExpr *>(elem.get())) {
                    if (dimIndex + 1 < targetType->dimensions.size()) {
                        appendElem(GenTypedInitializerList(*nested, targetType, dimIndex + 1));
                    } else {
                        appendElem(GenTypedInitializerList(*nested, targetType->elementType.get(), 0));
                    }
                } else {
                    appendElem(GenExpr(*elem));
                }
            }
            result += "}";
            if (targetType->IsFixedArray()) {
                return "{" + result + "}";
            }
            return result;
        }

        const UserTypeInfo *uti = nullptr;
        if (targetType && targetType->kind == TypeRef::Kind::UserType && !targetType->userTypeName.empty()) {
            uti = types.FindUserType(targetType->userTypeName);
        }

        for (std::size_t i = 0; i < initList.elements.size(); ++i) {
            const auto &elem = initList.elements[i];
            const TypeRef *fieldType = (uti && i < uti->fields.size()) ? uti->fields[i].type.get() : nullptr;
            if (!elem) {
                appendElem("{}");
            } else if (auto *nested = dynamic_cast<const InitializerListExpr *>(elem.get())) {
                appendElem(GenTypedInitializerList(*nested, fieldType, 0));
            } else {
                appendElem(GenExpr(*elem));
            }
        }
        result += "}";
        return result;
    }

    inline std::string CodeGenerator::GenFixedArrayIndex(std::string_view arrExpr, const TypeRef &type, const std::vector<ExprPtr> &indices) {
        std::string result(arrExpr);
        const bool hasOffsetSlot = (type.dimensions.size() == 1 && type.dimensions[0].lower > 0);
        for (std::size_t k = 0; k < indices.size() && k < type.dimensions.size(); ++k) {
            const int64_t lower = type.dimensions[k].lower;
            const int64_t upper = type.dimensions[k].upper;

            if (auto *lit = dynamic_cast<const IntLiteralExpr *>(indices[k].get())) {
                const int64_t idxVal = lit->value;
                const int64_t effectiveLower = hasOffsetSlot ? (lower - 1) : lower;
                if (idxVal < effectiveLower || idxVal > upper) {
                    sink.Error("Array index " + std::to_string(idxVal) + " out of bounds for dimension " + std::to_string(k) + " (expected " +
                                   std::to_string(lower) + " to " + std::to_string(upper) + ")",
                               lit->location);
                }
                std::string idxStr;
                if (hasOffsetSlot && idxVal == 0) {
                    idxStr = "0LL";
                } else if (hasOffsetSlot) {
                    idxStr = std::to_string(idxVal - lower + 1) + "LL";
                } else {
                    idxStr = std::to_string(idxVal - lower) + "LL";
                }
                result += "[static_cast<std::size_t>(" + idxStr + ")]";
            } else {
                std::string idxStr = GenExpr(*indices[k]);
                if (lower != 0) {
                    idxStr = "(" + idxStr + " - " + std::to_string(lower) + (hasOffsetSlot ? "LL + 1LL)" : "LL)");
                }
                const int64_t arraySize = upper - lower + 1 + (hasOffsetSlot ? 1 : 0);
                result += "[static_cast<std::size_t>(QBX::Array::BoundsCheck(" + idxStr + ", " + std::to_string(arraySize) + "LL))]";
            }
        }
        return result;
    }

    inline std::string CodeGenerator::FixedArrayDataPtrExpr(const TypeRef &type, const std::string &arrExpr) const {
        if (type.dimensions.size() == 1 && type.dimensions[0].lower > 0) {
            return "&" + arrExpr + "[1]";
        }
        std::string expr = "&" + arrExpr;
        for (std::size_t i = 0; i < type.dimensions.size(); ++i) {
            expr += "[0]";
        }
        return expr;
    }

    inline const TypeRef *CodeGenerator::LeafElementType(const TypeRef &type) const {
        const TypeRef *current = &type;
        while (current && current->IsArray() && current->elementType) {
            current = current->elementType.get();
        }
        return current;
    }

    inline int32_t CodeGenerator::MemTypeFlags(const TypeRef *type) {
        if (!type) {
            return 0;
        }
        switch (type->kind) {
        case TypeRef::Kind::Byte:
            return 8 | 512;
        case TypeRef::Kind::UnsignedByte:
            return 8 | 512 | 4096;
        case TypeRef::Kind::Integer:
            return 16 | 512;
        case TypeRef::Kind::UnsignedInteger:
            return 16 | 512 | 4096;
        case TypeRef::Kind::Long:
            return 32 | 512;
        case TypeRef::Kind::UnsignedLong:
            return 32 | 512 | 4096;
        case TypeRef::Kind::Integer64:
            return 64 | 512;
        case TypeRef::Kind::UnsignedInteger64:
            return 64 | 512 | 4096;
        case TypeRef::Kind::Offset:
            return static_cast<int32_t>(sizeof(intptr_t) * 8) | 512 | 16384;
        case TypeRef::Kind::UnsignedOffset:
            return static_cast<int32_t>(sizeof(intptr_t) * 8) | 512 | 4096 | 16384;
        case TypeRef::Kind::Single:
            return 32 | 1024;
        case TypeRef::Kind::Double:
            return 64 | 1024;
        case TypeRef::Kind::Float:
            return 256 | 1024;
        case TypeRef::Kind::String:
        case TypeRef::Kind::FixedString:
            return 2048;
        case TypeRef::Kind::Mem:
            return 8192;
        case TypeRef::Kind::Enum:
            return type->elementType ? MemTypeFlags(type->elementType.get()) : (32 | 512);
        case TypeRef::Kind::Bit:
            return 1 | 512;
        case TypeRef::Kind::UnsignedBit:
            return 1 | 512 | 4096;
        default:
            return 0;
        }
    }

    inline std::string CodeGenerator::GenMemBlockExpr(const CallExpr &call, bool elementOnly) {
        return GenMemBlockForExpr(!call.args.empty() ? call.args[0].get() : nullptr, elementOnly);
    }

    inline std::string CodeGenerator::GenMemBlockForExpr(const Expr *arg, bool elementOnly) {
        if (!arg) {
            return "QBX::type_mem_block{}";
        }
        auto makeWholeArrayBlock = [&](const std::string &arrExpr, const TypeRef &arrayType) -> std::string {
            const TypeRef *leaf = LeafElementType(arrayType);
            const std::string leafSize = leaf ? BasicTypeSizeExpr(*leaf) : "static_cast<int64_t>(0)";
            const std::string typeFlags = std::to_string(MemTypeFlags(leaf));
            if (arrayType.dynamicArray) {
                const std::string elemSize = BasicTypeSizeExpr(*arrayType.elementType);
                return "QBX::Memory::MakeBlock(reinterpret_cast<intptr_t>(" + arrExpr + ".data()), static_cast<int64_t>(" + arrExpr + ".size()) * " + elemSize +
                       ", " + leafSize + ", " + typeFlags + ")";
            }
            const std::string offsetExpr = IsFixedArrayDataContiguous(arrayType) ? FixedArrayDataPtrExpr(arrayType, arrExpr) : ("&(" + arrExpr + ")");
            return "QBX::Memory::MakeBlock(reinterpret_cast<intptr_t>(" + offsetExpr + "), " + BasicTypeSizeExpr(arrayType) + ", " + leafSize + ", " +
                   typeFlags + ")";
        };

        auto makeIndexedRemainderBlock = [&](const std::string &arrExpr, const TypeRef &arrayType, const std::string &elemExpr) -> std::string {
            const TypeRef *leaf = LeafElementType(arrayType);
            const std::string leafSize = leaf ? BasicTypeSizeExpr(*leaf) : "static_cast<int64_t>(0)";
            const std::string typeFlags = std::to_string(MemTypeFlags(leaf));
            std::string basePtr;
            std::string totalBytes;
            if (arrayType.dynamicArray) {
                const std::string elemSize = BasicTypeSizeExpr(*arrayType.elementType);
                basePtr = arrExpr + ".data()";
                totalBytes = "(static_cast<int64_t>(" + arrExpr + ".size()) * " + elemSize + ")";
            } else {
                basePtr = FixedArrayDataPtrExpr(arrayType, arrExpr);
                totalBytes = BasicTypeSizeExpr(arrayType);
            }
            return "([&]() { const auto *__qbc_arr_base = reinterpret_cast<const uint8_t*>(" + basePtr + "); auto &__qbc_arr_elem = (" + elemExpr +
                   "); const int64_t __qbc_arr_rem = static_cast<int64_t>(" + totalBytes +
                   ") - static_cast<int64_t>(reinterpret_cast<const uint8_t*>(&__qbc_arr_elem) - __qbc_arr_base); return "
                   "QBX::Memory::MakeBlock(reinterpret_cast<intptr_t>(&__qbc_arr_elem), __qbc_arr_rem, " +
                   leafSize + ", " + typeFlags + "); }())";
        };

        // Case 1: whole dynamic/fixed array passed as array()
        if (auto *callArg = dynamic_cast<const CallExpr *>(arg)) {
            if (callArg->args.empty()) {
                std::shared_ptr<TypeRef> localArrType = FindLocalArrayType(callArg->name);
                if (localArrType && localArrType->IsArray() && localArrType->elementType) {
                    return makeWholeArrayBlock(MangleVar(callArg->name, *localArrType), *localArrType);
                }
                Symbol *sym = symbols.Lookup(callArg->name, SymbolKind::Array);
                if (!sym && symbols.RootScope()) {
                    sym = symbols.RootScope()->LookupLocal(callArg->name, SymbolKind::Array);
                }
                if (sym && sym->type && sym->type->IsArray() && sym->type->elementType) {
                    std::string arrName = MangleVar(sym->name, *sym->type);
                    if (!sym->commonBlock.empty()) {
                        arrName = "COMMON_" + QBX::String::ToUpperIdentifier(sym->commonBlock) + "::" + arrName;
                    }
                    return makeWholeArrayBlock(arrName, *sym->type);
                }
            } else if (!elementOnly) {
                std::shared_ptr<TypeRef> localArrType = FindLocalArrayType(callArg->name);
                const TypeRef *arrType = localArrType.get();
                std::string arrName;
                if (arrType) {
                    arrName = MangleVar(callArg->name, *arrType);
                } else if (Symbol *sym = symbols.Lookup(callArg->name, SymbolKind::Array); sym && sym->type && sym->type->IsArray() && sym->type->elementType) {
                    arrType = sym->type.get();
                    arrName = MangleVar(sym->name, *sym->type, sym->commonBlock);
                }
                if (arrType && arrType->IsArray() && arrType->elementType && (arrType->dynamicArray || IsFixedArrayDataContiguous(*arrType))) {
                    return makeIndexedRemainderBlock(arrName, *arrType, GenExpr(*arg));
                }
            }
        }

        // Case 2: member array expression (e.g. Parent(0).a)
        if (arg->type && arg->type->IsArray() && arg->type->elementType) {
            return makeWholeArrayBlock(GenExpr(*arg), *arg->type);
        }

        // Case 2b: indexed member array element (e.g. Parent(0).a(5)) in _MEM(...)
        if (!elementOnly) {
            if (auto *idxArg = dynamic_cast<const IndexExpr *>(arg); idxArg && !idxArg->indices.empty() && idxArg->object && idxArg->object->type &&
                                                                     idxArg->object->type->IsArray() && idxArg->object->type->elementType) {
                const TypeRef &arrType = *idxArg->object->type;
                if (arrType.dynamicArray || IsFixedArrayDataContiguous(arrType)) {
                    return makeIndexedRemainderBlock(GenExpr(*idxArg->object), arrType, GenExpr(*arg));
                }
            }
        }

        // Case 3: scalar variable or single element in _MEMELEMENT(...)
        const std::string exprCode = GenExpr(*arg);
        const std::string logicalSize = arg->type ? BasicTypeSizeExpr(*arg->type) : "static_cast<int64_t>(sizeof(int32_t))";
        const std::string typeFlags = std::to_string(MemTypeFlags(arg->type.get()));
        return "QBX::Memory::MakeBlock(reinterpret_cast<intptr_t>(&(" + exprCode + ")), " + logicalSize + ", " + logicalSize + ", " + typeFlags + ")";
    }

    inline bool CodeGenerator::IsFixedArrayDataContiguous(const TypeRef &type) const {
        return type.IsFixedArray();
    }

} // namespace QBC
