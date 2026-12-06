// QBX64 Compiler
// Copyright (c) 2026, QB64 Phoenix Edition Team

#pragma once

// Parser — recursive-descent, hand-written, zero external dependencies.
//
// Design notes:
//  - Driven by the Lexer pull interface; the parser owns one Lexer instance.
//  - No boost::spirit, no yacc/bison. All grammar rules are plain C++ methods.
//  - Precedence climbing is used for expression parsing, modelled on the QB64-PE
//    isoperator() table in og/qb64pe/source/qb64pe.bas (from tightest to loosest:
//    ^, * /, \, MOD, + -, comparisons, AND, OR, XOR, EQV, IMP, _ANDALSO, _ORELSE).
//  - Error recovery: the parser skips to the next Newline on a syntax error
//    so that diagnostics are collected for the whole file in one pass.
//  - The parser produces a TranslationUnit (AST root) which is then handed to
//    the SemanticAnalyzer.

#include "ast.hpp"
#include "builtins.hpp"
#include "diagnostics.hpp"
#include "lexer.hpp"
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace QBC {

    // Operator precedence levels mirror og/qb64pe/source/qb64pe.bas isoperator().
    // Higher numeric values bind tighter.
    enum class Precedence : int {
        OrElse = 1,  // _ORELSE
        AndAlso = 2, // _ANDALSO
        Imp = 3,
        Eqv = 4,
        Xor = 5,
        Or = 6,
        And = 7,
        Relational = 10, // =, <>, <, >, <=, >=
        Shift = 11,      // _SHL, _SHR, _ROL, _ROR
        Additive = 12,   // +, -
        Mod = 13,
        IntegerDivide = 14,
        Multiplicative = 15, // *, /
        Power = 17,          // ^ (right-associative)
    };

    class Parser {
      public:
        // Constructs a parser over an in-memory source buffer.
        // 'filename' is forwarded to the Lexer for SourceLocation.
        Parser(std::string_view source, std::string filename, DiagnosticSink &sink);

        // Parse the entire source and return the translation unit.
        // After this call, sink may contain errors/warnings.
        TranslationUnit Parse();

      private:
        Lexer lexer;
        DiagnosticSink &sink;

        Token current;  // The current (most-recently-consumed) token
        Token previous; // The token consumed immediately before 'current'
        Token peeked;   // Look-ahead (filled on first Peek())
        bool hasPeek = false;
        Token peeked2; // Second look-ahead (filled on first Peek2())
        bool hasPeek2 = false;
        Token peeked3; // Third look-ahead (filled on first Peek3())
        bool hasPeek3 = false;

        // Stack of loop variables closed by a shared NEXT (e.g. NEXT d, c, b pushes c then b).
        std::vector<std::string> pendingNextVars;

        // ── Token management ──────────────────────────────────────────────────────
        Token Peek();
        Token Peek2(); // Second look-ahead: the token after Peek()
        Token Peek3(); // Third look-ahead: the token after Peek2()
        Token Advance();
        bool Check(TokenKind kind);
        bool Match(TokenKind kind);
        Token Expect(TokenKind kind, std::string_view errorMsg);
        void SkipNewlines();
        void SyncToNextStatement(); // Error-recovery: skip to next Newline or Eof

        [[nodiscard]] SourceLocation Loc() const {
            return current.location;
        }

        // ── Statement parsers ─────────────────────────────────────────────────────
        StmtPtr ParseStatement();
        StmtPtr ParseBlock(TokenKind terminator1, TokenKind terminator2 = TokenKind::Eof);
        StmtPtr ParseForBody(const std::string &loopVar);

        StmtPtr ParseDim(bool isRedim);
        StmtPtr ParseOption();
        StmtPtr ParseConst();
        StmtPtr ParseDefType();
        StmtPtr ParseIf();
        StmtPtr ParseSelect();
        StmtPtr ParseFor();
        StmtPtr ParseDo();
        StmtPtr ParseWhile();
        StmtPtr ParseSub();
        StmtPtr ParseFunction();
        StmtPtr ParseDef();
        StmtPtr ParseDefSeg();
        StmtPtr ParseDefFn();
        StmtPtr ParseDeclare();
        StmtPtr ParseTypeDef();
        StmtPtr ParseEnumDef();
        StmtPtr ParsePrint();
        StmtPtr ParseDraw();
        StmtPtr ParseWrite();
        StmtPtr ParseSeek();
        StmtPtr ParseIoctl();
        StmtPtr ParseOut();
        StmtPtr ParseRun();
        StmtPtr ParseChain();
        StmtPtr ParseInput();
        StmtPtr ParseOpen();
        StmtPtr ParseClose();
        StmtPtr ParseLine(); // LINE INPUT or LINE (graphics)
        StmtPtr ParseGraphicsLine(const Token &start);
        StmtPtr ParseCircle();
        StmtPtr ParsePaint();
        StmtPtr ParsePalette();
        StmtPtr ParsePset(bool isPreset);
        StmtPtr ParseWindow();
        StmtPtr ParseView();
        StmtPtr ParseViewPrint();
        Coordinate ParseCoordinate(const char *what);
        StmtPtr ParseOn(); // ON ERROR / ON event GOSUB
        StmtPtr ParseLock(bool isUnlock);
        StmtPtr ParseKey();
        StmtPtr ParseResume();
        StmtPtr ParseError();
        StmtPtr ParseAssert();
        StmtPtr ParseCommon();
        StmtPtr ParseShared();
        StmtPtr ParseData();
        StmtPtr ParseField();
        StmtPtr ParseLSet(bool isRset);
        StmtPtr ParseMidStmt();
        StmtPtr ParseAscStmt(SourceLocation loc);
        StmtPtr ParseRead();
        StmtPtr ParseRestore();
        StmtPtr ParseErase();
        StmtPtr ParseSwap();
        StmtPtr ParseExit();
        StmtPtr ParseGetPut(bool isGet);
        StmtPtr ParseCall();
        StmtPtr ParseGoto();           // GOTO label|number
        StmtPtr ParseLabel();          // label: statement
        StmtPtr ParseLineNumberStmt(); // [lineNumber] [statement]
        StmtPtr ParseAssignOrCall();   // Ambiguous: could be assignment or sub call
        StmtPtr ParseTimer();          // TIMER ON / OFF / STOP
        StmtPtr ParseDepthBuffer();    // _DEPTHBUFFER ON / OFF / LOCK / _CLEAR [, handle]
        StmtPtr ParseSignal();         // SIGNAL[(n)] [ON / OFF / STOP] or SIGNAL n [, pid]
        StmtPtr ParseUEvent();         // UEVENT[(n)] [ON / OFF / STOP]
        StmtPtr ParseSetUEvent();      // SETUEVENT [channel]
        StmtPtr ParsePen();            // PEN ON / OFF / STOP
        StmtPtr ParseStrig();          // STRIG[(n)] ON / OFF / STOP
        StmtPtr ParseSystemLike();
        StmtPtr ParseMetaDefine();
        StmtPtr ParseColor();
        StmtPtr ParseKeywordCallStmt(std::string_view name);
        StmtPtr ParseSound();
        StmtPtr ParseRandomize();
        StmtPtr ParseShell();
        StmtPtr ParseScreen();
        StmtPtr ParseMapTriangle();
        StmtPtr ParsePutImage();
        // Slurp all tokens until EOL — for complex-syntax statements whose full AST
        // is not yet implemented (CIRCLE, PSET, _PUTIMAGE, etc.).
        StmtPtr ParseOpaqueStmt(std::string_view name);
        StmtPtr ParseGosub();
        StmtPtr ParseReturn();
        StmtPtr ParseLet();

        // ── Expression parsers (precedence climbing) ──────────────────────────────
        ExprPtr ParseExpr();
        ExprPtr ParseExprPrec(int minPrec);
        ExprPtr ParseUnary();
        ExprPtr ParsePostfix(ExprPtr base);
        ExprPtr ParsePrimary();
        ExprPtr ParseCallArgs(std::string name, SourceLocation loc);
        ExprPtr ParseLenArgs(const VariableExpr &var);
        ExprPtr ParseMemGetArgs(const VariableExpr &var);
        ExprPtr ParseMkArgs(const VariableExpr &var);
        ExprPtr ParseCvArgs(const VariableExpr &var);
        ExprPtr ParseValArgs(const VariableExpr &var);

        // ── Type spec parsers ─────────────────────────────────────────────────────
        TypeRef ParseTypeRef();
        std::optional<TypeRef> ParseOptionalAs();

        // ── Helpers ───────────────────────────────────────────────────────────────
        DimDecl ParseOneDimDecl(bool isRedim);
        ParamDecl ParseOneParam();
        std::vector<ParamDecl> ParseParamList();
        [[nodiscard]] bool IsNameToken(const Token &token) const;
        [[nodiscard]] bool IsStatementSeparator(TokenKind kind) const;
        [[nodiscard]] bool IsStatementEnd(TokenKind kind) const;
        [[nodiscard]] bool IsTypeStart(const Token &token);
        [[nodiscard]] bool IsCastTypeFollowing();

        // Parse a dotted identifier such as "summer.day" after the first token
        // has already been consumed. Returns the concatenated name and consumes
        // any trailing ".ident" segments.
        [[nodiscard]] std::string ParseDottedName(const Token &first);

        MapPoint ParseMapPoint(bool allowZ);

        [[nodiscard]] int OperatorPrecedence(TokenKind op) const;
        [[nodiscard]] bool IsBinaryOp(TokenKind op) const;
    };

    inline bool Parser::IsStatementSeparator(TokenKind kind) const {
        return kind == TokenKind::Newline || kind == TokenKind::Colon || kind == TokenKind::Eof || kind == TokenKind::Semicolon || kind == TokenKind::KwThen ||
               kind == TokenKind::KwElse || kind == TokenKind::KwTo || kind == TokenKind::KwStep;
    }

    inline bool Parser::IsStatementEnd(TokenKind kind) const {
        return kind == TokenKind::Newline || kind == TokenKind::Colon || kind == TokenKind::Eof || kind == TokenKind::KwElse;
    }

} // namespace QBC

namespace QBC {

    inline Parser::Parser(std::string_view source, std::string filename, DiagnosticSink &sink) : lexer(source, std::move(filename), sink), sink(sink) {}

    inline TranslationUnit Parser::Parse() {
        TranslationUnit tu;
        current = Token();
        previous = Token{TokenKind::Eof, {}, SourceLocation{}};
        hasPeek = false;
        pendingNextVars.clear();

        SkipNewlines();
        while (!Check(TokenKind::Eof)) {
            if (Peek().IsMeta()) {
                SyncToNextStatement();
                SkipNewlines();
                continue;
            }
            StmtPtr stmt = ParseStatement();
            if (stmt) {
                tu.statements.push_back(std::move(stmt));
            } else {
                SyncToNextStatement();
            }
            SkipNewlines();
        }
        return tu;
    }

    inline Token Parser::Peek() {
        if (!hasPeek) {
            peeked = lexer.NextToken();
            hasPeek = true;
        }
        return peeked;
    }

    inline Token Parser::Peek2() {
        // Ensure the first lookahead is filled.
        if (!hasPeek) {
            peeked = lexer.NextToken();
            hasPeek = true;
        }
        // Fill the second lookahead from the lexer.
        if (!hasPeek2) {
            peeked2 = lexer.NextToken();
            hasPeek2 = true;
        }
        return peeked2;
    }

    inline Token Parser::Peek3() {
        // Ensure the first two lookaheads are filled.
        if (!hasPeek) {
            peeked = lexer.NextToken();
            hasPeek = true;
        }
        if (!hasPeek2) {
            peeked2 = lexer.NextToken();
            hasPeek2 = true;
        }
        // Fill the third lookahead from the lexer.
        if (!hasPeek3) {
            peeked3 = lexer.NextToken();
            hasPeek3 = true;
        }
        return peeked3;
    }

    inline Token Parser::Advance() {
        previous = current;
        if (hasPeek) {
            current = peeked;
            // Shift second lookahead down if present.
            if (hasPeek2) {
                peeked = peeked2;
                peeked2 = peeked3;
                hasPeek2 = hasPeek3;
                hasPeek3 = false;
            } else {
                hasPeek = false;
            }
        } else {
            current = lexer.NextToken();
        }
        return current;
    }

    inline bool Parser::Check(TokenKind kind) {
        return Peek().kind == kind;
    }

    inline bool Parser::Match(TokenKind kind) {
        if (Check(kind)) {
            Advance();
            return true;
        }
        return false;
    }

    inline Token Parser::Expect(TokenKind kind, std::string_view errorMsg) {
        Token t = Peek();
        if (t.kind != kind) {
            sink.Error(std::string(errorMsg), t.location);
            return t;
        }
        return Advance();
    }

    inline void Parser::SkipNewlines() {
        while (Match(TokenKind::Newline) || Match(TokenKind::Colon)) {
        }
    }

    inline void Parser::SyncToNextStatement() {
        while (!Check(TokenKind::Eof) && !Check(TokenKind::Newline)) {
            Advance();
        }
        SkipNewlines();
    }

    inline StmtPtr Parser::ParseStatement() {
        Token t = Peek();
        if (t.kind == TokenKind::IntegerLiteral || t.kind == TokenKind::FloatLiteral) {
            return ParseLineNumberStmt();
        }
        if (IsNameToken(t)) {
            TokenKind k = Peek2().kind;
            if (k == TokenKind::Dot || (k == TokenKind::FloatLiteral && !Peek2().text.empty() && Peek2().text[0] == '.')) {
                if (t.location.offset + t.location.length == Peek2().location.offset) {
                    return ParseAssignOrCall();
                }
            }
        }

        switch (t.kind) {
        case TokenKind::KwDim:
            return ParseDim(false);
        case TokenKind::KwStatic:
            if (Peek2().kind == TokenKind::KwSub) {
                Advance(); // consume KwStatic
                auto stmt = ParseSub();
                if (auto *p = dynamic_cast<SubDefStmt *>(stmt.get()))
                    p->isStatic = true;
                return stmt;
            }
            if (Peek2().kind == TokenKind::KwFunction) {
                Advance(); // consume KwStatic
                auto stmt = ParseFunction();
                if (auto *p = dynamic_cast<FunctionDefStmt *>(stmt.get()))
                    p->isStatic = true;
                return stmt;
            }
            if (Peek2().kind == TokenKind::KwDef) {
                Advance(); // consume KwStatic
                auto stmt = ParseDef();
                if (auto *p = dynamic_cast<FunctionDefStmt *>(stmt.get()))
                    p->isStatic = true;
                return stmt;
            }
            return ParseDim(false);
        case TokenKind::KwRedim:
            return ParseDim(true);
        case TokenKind::KwConst:
            return ParseConst();
        case TokenKind::KwDefInt:
        case TokenKind::KwDefSng:
        case TokenKind::KwDefDbl:
        case TokenKind::KwDefLng:
        case TokenKind::KwDefStr:
            return ParseDefType();
        case TokenKind::KwOption:
            return ParseOption();
        case TokenKind::KwPrint:
        case TokenKind::KwLprint:
        case TokenKind::KwExtEcho:
            return ParsePrint();
        case TokenKind::KwBeep:
            return ParseKeywordCallStmt(KeywordName(TokenKind::KwBeep));
        case TokenKind::KwInput:
            return ParseInput();
        case TokenKind::KwIf:
            return ParseIf();
        case TokenKind::KwSelect:
            return ParseSelect();
        case TokenKind::KwFor:
            return ParseFor();
        case TokenKind::KwDo:
            return ParseDo();
        case TokenKind::KwWhile:
            return ParseWhile();
        case TokenKind::KwSub:
            return ParseSub();
        case TokenKind::KwFunction:
            return ParseFunction();
        case TokenKind::KwDef:
            return ParseDef();
        case TokenKind::KwDeclare:
            return ParseDeclare();
        case TokenKind::KwType:
            return ParseTypeDef();
        case TokenKind::KwExtEnum:
            return ParseEnumDef();
        case TokenKind::KwOpen:
            return ParseOpen();
        case TokenKind::KwClose:
            return ParseClose();
        case TokenKind::KwLine:
            return ParseLine();
        case TokenKind::KwCls:
            return ParseKeywordCallStmt(KeywordName(TokenKind::KwCls));
        case TokenKind::KwGoto:
            return ParseGoto();
        case TokenKind::KwOn:
            return ParseOn();
        case TokenKind::KwResume:
            return ParseResume();
        case TokenKind::KwError:
            return ParseError();
        case TokenKind::KwAssert:
            return ParseAssert();
        case TokenKind::KwRead:
            return ParseRead();
        case TokenKind::KwRestore:
            return ParseRestore();
        case TokenKind::KwData:
            return ParseData();
        case TokenKind::KwCommon:
            return ParseCommon();
        case TokenKind::KwShared:
            return ParseShared();
        case TokenKind::KwErase:
            return ParseErase();
        case TokenKind::KwSwap:
            return ParseSwap();
        case TokenKind::KwExit:
            return ParseExit();
        case TokenKind::KwGet:
            return ParseGetPut(true);
        case TokenKind::KwPut:
            return ParseGetPut(false);
        case TokenKind::KwCall:
        case TokenKind::KwCalls:
            return ParseCall();
        case TokenKind::KwScreen:
            return ParseScreen();
        case TokenKind::KwSound:
            return ParseSound();
        case TokenKind::KwColor:
            return ParseColor();
        case TokenKind::KwExtDest:
            return ParseKeywordCallStmt(KeywordName(TokenKind::KwExtDest));
        case TokenKind::KwExtSource:
            return ParseKeywordCallStmt(KeywordName(TokenKind::KwExtSource));
        case TokenKind::KwExtFreeImage:
            return ParseKeywordCallStmt(KeywordName(TokenKind::KwExtFreeImage));
        case TokenKind::KwExtDefine:
            return ParseMetaDefine();

        case TokenKind::KwLock:
            return ParseLock(false);
        case TokenKind::KwUnlock:
            return ParseLock(true);
        case TokenKind::KwKey:
            return ParseKey();
        case TokenKind::KwSystem:
        case TokenKind::KwEnd:
            return ParseSystemLike();
        // ── Simple statement keywords (comma-separated expression args) ──────────
        case TokenKind::KwSleep:
            return ParseKeywordCallStmt(KeywordName(TokenKind::KwSleep));
        case TokenKind::KwRandomize:
            return ParseRandomize();
        case TokenKind::KwShell:
            return ParseShell();
        case TokenKind::KwWidth:
            return ParseKeywordCallStmt(KeywordName(TokenKind::KwWidth));
        case TokenKind::KwPcopy:
            return ParseKeywordCallStmt(KeywordName(TokenKind::KwPcopy));
        case TokenKind::KwKill:
            return ParseKeywordCallStmt(KeywordName(TokenKind::KwKill));
        case TokenKind::KwMkdir:
            return ParseKeywordCallStmt(KeywordName(TokenKind::KwMkdir));
        case TokenKind::KwRmdir:
            return ParseKeywordCallStmt(KeywordName(TokenKind::KwRmdir));
        case TokenKind::KwChdir:
            return ParseKeywordCallStmt(KeywordName(TokenKind::KwChdir));
        case TokenKind::KwPoke:
            return ParseKeywordCallStmt(KeywordName(TokenKind::KwPoke));
        case TokenKind::KwOut:
            return ParseOut();
        case TokenKind::KwRun:
            return ParseRun();
        case TokenKind::KwChain:
            return ParseChain();
        case TokenKind::KwPlay:
            return ParseKeywordCallStmt(KeywordName(TokenKind::KwPlay));
        case TokenKind::KwWrite:
            return ParseWrite();
        case TokenKind::KwStop:
            return ParseKeywordCallStmt(KeywordName(TokenKind::KwStop));
        case TokenKind::KwSeek:
            return ParseSeek();
        case TokenKind::KwIoctl:
            return ParseIoctl();
        case TokenKind::KwEnviron:
            return ParseKeywordCallStmt(KeywordName(TokenKind::KwEnviron));
        case TokenKind::KwField:
            return ParseField();
        // LET is just a syntactic prefix before an assignment.
        case TokenKind::KwLet:
            return ParseLet();
        // GOSUB / RETURN use dedicated AST nodes.
        case TokenKind::KwGosub:
            return ParseGosub();
        case TokenKind::KwReturn:
            return ParseReturn();
        // ── Graphics statements with coordinate-tuple syntax ─────────────────
        case TokenKind::KwCircle:
            return ParseCircle();
        case TokenKind::KwPaint:
            return ParsePaint();
        case TokenKind::KwPset:
            return ParsePset(false);
        case TokenKind::KwPreset:
            return ParsePset(true);
        case TokenKind::KwDraw:
            return ParseDraw();
        case TokenKind::KwView:
            return ParseView();
        case TokenKind::KwWindow:
            return ParseWindow();
        case TokenKind::KwPalette:
            return ParsePalette();
        case TokenKind::KwPen:
            return ParsePen();
        case TokenKind::KwLocate:
            return ParseKeywordCallStmt(KeywordName(TokenKind::KwLocate));
        case TokenKind::KwLset:
            return ParseLSet(false);
        case TokenKind::KwRset:
            return ParseLSet(true);
        case TokenKind::KwMid:
            return ParseMidStmt();
        case TokenKind::KwExtPutImage:
            Advance();
            return ParsePutImage();
        case TokenKind::Shl:
        case TokenKind::Shr:
        case TokenKind::Rol:
        case TokenKind::Ror:
        case TokenKind::KwExtBuiltin: {
            if (Peek().builtinId == BuiltinId::Mid) {
                return ParseMidStmt();
            }
            if (Peek().builtinId == BuiltinId::Timer) {
                return ParseTimer();
            }
            if (Peek().builtinId == BuiltinId::DepthBuffer) {
                return ParseDepthBuffer();
            }
            if (Peek().builtinId == BuiltinId::Signal || QBX::String::ToUpper(Peek().text) == Keyword::K_SIGNAL) {
                return ParseSignal();
            }
            if (Peek().builtinId == BuiltinId::UEvent || QBX::String::ToUpper(Peek().text) == Keyword::K_UEVENT) {
                return ParseUEvent();
            }
            if (Peek().builtinId == BuiltinId::Strig) {
                return ParseStrig();
            }
            if (Peek().builtinId == BuiltinId::SetUEvent || QBX::String::ToUpper(Peek().text) == Keyword::K_SETUEVENT) {
                return ParseSetUEvent();
            }
            if (QBX::String::ToUpper(Peek().text) == Keyword::K_TRON || QBX::String::ToUpper(Peek().text) == Keyword::K_TROFF) {
                Token unsupported = Advance();
                sink.Error("Statement '" + unsupported.text + "' is not supported", unsupported.location);
                SyncToNextStatement();
                return nullptr;
            }
            return ParseAssignOrCall();
        }
        default:
            return ParseAssignOrCall();
        }
    }

    inline StmtPtr Parser::ParseBlock(TokenKind terminator1, TokenKind terminator2) {
        auto block = std::make_unique<BlockStmt>();
        block->location = Peek().location;

        SkipNewlines();
        while (!Check(TokenKind::Eof) && !Check(terminator1) && !Check(terminator2)) {
            StmtPtr stmt = ParseStatement();
            if (stmt)
                block->body.push_back(std::move(stmt));
            else
                SyncToNextStatement();
            SkipNewlines();
        }
        return block;
    }

    inline DimDecl Parser::ParseOneDimDecl(bool isRedim) {
        (void)isRedim;
        DimDecl decl;
        if (!isRedim) {
            while (true) {
                if (Match(TokenKind::KwExtDynamic)) {
                    decl.forceDynamicArray = true;
                    continue;
                }
                if (Match(TokenKind::KwExtStatic)) {
                    decl.forceFixedArray = true;
                    continue;
                }
                break;
            }
        }
        Token nameTok = Peek();
        if (IsNameToken(nameTok) || nameTok.kind == TokenKind::KwExtBuiltin) {
            decl.name = Advance().text;
            if (!isRedim) {
                while (Check(TokenKind::Dot) || (Peek().kind == TokenKind::FloatLiteral && !Peek().text.empty() && Peek().text[0] == '.')) {
                    if (Check(TokenKind::Dot)) {
                        decl.name += ".";
                        Advance();
                        if (IsNameToken(Peek())) {
                            decl.name += Advance().text;
                        }
                    } else {
                        decl.name += Advance().text;
                    }
                }
            }
        } else {
            sink.Error("expected variable name in DIM/REDIM", nameTok.location);
            return decl;
        }

        // Helper: parse a comma-separated list of (optional lower TO) upper expressions.
        auto parseDimSpecs = [&](std::vector<DimDecl::DimSpec> &specs) {
            do {
                DimDecl::DimSpec spec;
                ExprPtr first = ParseExpr();
                if (Match(TokenKind::KwTo)) {
                    spec.lower = std::move(first);
                    spec.upper = ParseExpr();
                } else {
                    spec.upper = std::move(first);
                }
                specs.push_back(std::move(spec));
            } while (Match(TokenKind::Comma));
        };

        // For REDIM, handle multi-level member chain: name(idx1).m1(idx2).m2(newdims)
        // Strategy: build an ExprPtr chain incrementally.  After each (args) block, if the
        // next token is '.', the args were subscripts (chain continues); otherwise they are
        // the new dimension specs (end of chain).
        if (isRedim) {
            ExprPtr chain;

            if (Check(TokenKind::Dot)) {
                // Scalar.member case: no subscript for the base.
                auto v = std::make_unique<VariableExpr>();
                v->location = nameTok.location;
                v->name = decl.name;
                v->tokenKind = nameTok.kind;
                v->builtinId = nameTok.builtinId;
                chain = std::move(v);
            } else if (Match(TokenKind::LParen)) {
                // Parse (args) for the base.
                std::vector<DimDecl::DimSpec> parsedArgs;
                if (!Check(TokenKind::RParen)) {
                    parseDimSpecs(parsedArgs);
                }
                Expect(TokenKind::RParen, "expected ')' after DIM/REDIM bounds");

                if (Check(TokenKind::Dot)) {
                    // args were subscripts; start chain as IndexExpr(name, args)
                    auto idxExpr = std::make_unique<IndexExpr>();
                    idxExpr->location = nameTok.location;
                    idxExpr->name = decl.name;
                    for (DimDecl::DimSpec &spec : parsedArgs) {
                        idxExpr->indices.push_back(std::move(spec.upper));
                    }
                    chain = std::move(idxExpr);
                } else {
                    // No '.' follows: parsedArgs are the new dimension specs (plain REDIM).
                    decl.dimensions = std::move(parsedArgs);
                    // Fall through to type parsing (no member chain).
                    chain = nullptr; // signal: not a chain
                }
            }

            // If chain is non-null, we're in member chain mode.
            if (chain) {
                // Loop: consume .memberName(args) until args are final bounds (no '.' after).
                while (Check(TokenKind::Dot)) {
                    Advance(); // consume '.'
                    Token memberTok = Peek();
                    if (memberTok.kind != TokenKind::Identifier && memberTok.kind != TokenKind::FunctionIdent && memberTok.kind != TokenKind::KwExtBuiltin) {
                        sink.Error("expected member name after '.' in REDIM", memberTok.location);
                        return decl;
                    }
                    std::string memberName = Advance().text;

                    Expect(TokenKind::LParen, "expected '(' after member name in REDIM");
                    std::vector<DimDecl::DimSpec> parsedArgs;
                    if (!Check(TokenKind::RParen)) {
                        parseDimSpecs(parsedArgs);
                    }
                    Expect(TokenKind::RParen, "expected ')' after REDIM member bounds/subscript");

                    if (Check(TokenKind::Dot)) {
                        // Chain continues: these were subscripts for memberName.
                        auto memExpr = std::make_unique<MemberExpr>();
                        memExpr->object = std::move(chain);
                        memExpr->member = memberName;
                        auto idxExpr = std::make_unique<IndexExpr>();
                        idxExpr->object = std::move(memExpr);
                        for (DimDecl::DimSpec &spec : parsedArgs) {
                            idxExpr->indices.push_back(std::move(spec.upper));
                        }
                        chain = std::move(idxExpr);
                    } else {
                        // End of chain: parsedArgs are the new dimension specs.
                        decl.memberObject = std::move(chain);
                        decl.name = memberName;
                        decl.dimensions = std::move(parsedArgs);
                        goto done_chain;
                    }
                }
                // Loop exited without finding final bounds — error.
                sink.Error("expected member access in REDIM chain", Peek().location);
                return decl;
            done_chain:;
            }
            // chain == null: plain REDIM (dimensions already set), fall through to type parsing.
        } else {
            // DIM (not REDIM): parse standard array bounds.
            if (Match(TokenKind::LParen)) {
                if (Check(TokenKind::RParen)) {
                    DimDecl::DimSpec spec;
                    spec.unspecified = true;
                    decl.dimensions.push_back(std::move(spec));
                } else {
                    do {
                        DimDecl::DimSpec spec;
                        ExprPtr first = ParseExpr();
                        if (Match(TokenKind::KwTo)) {
                            spec.lower = std::move(first);
                            spec.upper = ParseExpr();
                        } else {
                            spec.upper = std::move(first);
                        }
                        decl.dimensions.push_back(std::move(spec));
                    } while (Match(TokenKind::Comma));
                }
                Expect(TokenKind::RParen, "expected ')' after DIM bounds");
            }
        }

        // Optional _STATIC / _DYNAMIC array modifier (QB64-PE array field style).
        if (!isRedim) {
            while (true) {
                if (Match(TokenKind::KwExtDynamic)) {
                    decl.forceDynamicArray = true;
                    continue;
                }
                if (Match(TokenKind::KwExtStatic)) {
                    decl.forceFixedArray = true;
                    continue;
                }
                break;
            }
        }

        std::optional<TypeRef> asType = ParseOptionalAs();
        if (asType.has_value()) {
            decl.type = asType.value();
        } else {
            TypeRef::Kind suffixKind = TypeKindFromSuffix(decl.name);
            if (suffixKind != TypeRef::Kind::Unknown) {
                decl.type = TypeRefValueFromSuffix(decl.name);
            }
        }

        if (Match(TokenKind::Eq)) {
            decl.initializer = ParseExpr();
        }

        return decl;
    }

    inline StmtPtr Parser::ParseDim(bool isRedim) {
        Token start = Advance();
        auto stmt = std::make_unique<DimStmt>();
        stmt->location = start.location;
        stmt->isRedim = isRedim;

        bool stmtShared = false;
        bool stmtStatic = (start.kind == TokenKind::KwStatic);
        bool stmtExtDynamic = false;
        bool stmtExtStatic = false;
        while (true) {
            if (Match(TokenKind::KwShared)) {
                stmtShared = true;
                continue;
            }
            if (Match(TokenKind::KwStatic)) {
                stmtStatic = true;
                continue;
            }
            if (!isRedim) {
                if (Match(TokenKind::KwExtDynamic)) {
                    stmtExtDynamic = true;
                    continue;
                }
                if (Match(TokenKind::KwExtStatic)) {
                    stmtExtStatic = true;
                    continue;
                }
            }
            break;
        }

        if (isRedim) {
            if (Match(TokenKind::KwPreserve) || Match(TokenKind::KwExtPreserve)) {
                stmt->isPreserve = true;
            } else if (Match(TokenKind::KwExtRetain)) {
                stmt->isPreserve = true;
                stmt->isRetain = true;
            }
        }

        std::optional<TypeRef> sharedType;
        if (Match(TokenKind::KwAs)) {
            sharedType = ParseTypeRef();
        }

        do {
            DimDecl decl = ParseOneDimDecl(isRedim);
            if (decl.type.kind == TypeRef::Kind::Unknown && sharedType.has_value()) {
                decl.type = sharedType.value();
            }
            decl.isShared = stmtShared;
            decl.isStatic = stmtStatic;
            if (!decl.forceDynamicArray && !decl.forceFixedArray) {
                if (stmtExtDynamic) {
                    decl.forceDynamicArray = true;
                }
                if (stmtExtStatic) {
                    decl.forceFixedArray = true;
                }
            }
            if (stmtExtDynamic && stmtExtStatic) {
                decl.forceDynamicArray = true;
                decl.forceFixedArray = true;
            }
            stmt->decls.push_back(std::move(decl));
        } while (Match(TokenKind::Comma));

        return stmt;
    }

    inline StmtPtr Parser::ParseMetaDefine() {
        Token start = Advance();
        auto stmt = std::make_unique<DefineStmt>();
        stmt->location = start.location;

        auto toUpper = [](char ch) -> char {
            if (ch >= 'a' && ch <= 'z') {
                return static_cast<char>(ch - 'a' + 'A');
            }
            return ch;
        };

        auto parseLetter = [&](const Token &tok) -> std::optional<char> {
            if (tok.kind != TokenKind::Identifier || tok.text.empty() || tok.text.size() > 1) {
                sink.Error("_DEFINE range expects a single letter", tok.location);
                return std::nullopt;
            }
            char letter = toUpper(tok.text[0]);
            if (letter < 'A' || letter > 'Z') {
                sink.Error("_DEFINE range expects a letter A-Z", tok.location);
                return std::nullopt;
            }
            return letter;
        };

        if (Check(TokenKind::Eof) || Check(TokenKind::Newline) || Check(TokenKind::Colon)) {
            sink.Error("_DEFINE requires letter ranges and a type", start.location);
            return stmt;
        }

        do {
            Token firstTok = Peek();
            if (firstTok.kind != TokenKind::Identifier) {
                sink.Error("_DEFINE expects a letter range", firstTok.location);
                break;
            }
            Advance();
            auto first = parseLetter(firstTok);
            char last = first.value_or('A');
            if (Match(TokenKind::Minus)) {
                Token lastTok = Peek();
                if (lastTok.kind != TokenKind::Identifier) {
                    sink.Error("_DEFINE range expects ending letter after '-'", lastTok.location);
                } else {
                    Advance();
                    if (auto parsed = parseLetter(lastTok)) {
                        last = *parsed;
                    }
                }
            }
            if (first) {
                if (*first > last) {
                    std::swap(*first, last);
                }
                stmt->ranges.emplace_back(*first, last);
            }
        } while (Match(TokenKind::Comma));

        Match(TokenKind::KwAs); // AS is optional in _DEFINE

        stmt->type = ParseTypeRef();
        if (stmt->type.kind == TypeRef::Kind::Unknown) {
            sink.Error("_DEFINE requires a valid data type", Peek().location);
        }

        return stmt;
    }

    inline StmtPtr Parser::ParseOption() {
        Token start = Advance();

        if (!Match(TokenKind::KwBase)) {
            sink.Error("only OPTION BASE is currently supported", start.location);
            while (!Check(TokenKind::Eof) && !IsStatementEnd(Peek().kind)) {
                Advance();
            }
            return nullptr;
        }

        auto stmt = std::make_unique<OptionBaseStmt>();
        stmt->location = start.location;

        Token valueTok = Peek();
        if (!Match(TokenKind::IntegerLiteral)) {
            sink.Error("expected 0 or 1 after OPTION BASE", valueTok.location);
            return stmt;
        }

        int64_t baseValue = static_cast<int64_t>(current.numericValue);
        if (baseValue != 0 && baseValue != 1) {
            sink.Error("OPTION BASE value must be 0 or 1", current.location);
            baseValue = 0;
        }
        stmt->base = static_cast<int32_t>(baseValue);
        return stmt;
    }

    inline StmtPtr Parser::ParseConst() {
        Token start = Advance();
        std::optional<TypeRef> sharedConstType;
        if (Match(TokenKind::KwAs)) {
            sharedConstType = ParseTypeRef();
        }

        auto parseOneConst = [this, &start, &sharedConstType]() -> std::unique_ptr<ConstStmt> {
            auto stmt = std::make_unique<ConstStmt>();
            stmt->location = start.location;
            Token nameTok = Peek();
            if (!IsNameToken(nameTok)) {
                sink.Error("expected constant name", nameTok.location);
                nameTok = Token{TokenKind::Identifier, "", nameTok.location};
            } else {
                Advance();
            }
            stmt->name = nameTok.text;

            if (Match(TokenKind::Percent)) {
                stmt->name += "%";
            } else if (Match(TokenKind::Bang)) {
                stmt->name += "!";
            } else if (Match(TokenKind::Ampersand)) {
                stmt->name += "&";
            } else if (Match(TokenKind::At)) {
                stmt->name += "@";
            }

            if (Match(TokenKind::KwAs)) {
                stmt->declaredType = ParseTypeRef();
            } else if (sharedConstType.has_value()) {
                stmt->declaredType = sharedConstType.value();
            }

            Expect(TokenKind::Eq, "expected '=' in CONST");
            stmt->value = ParseExpr();

            // CONST initializers must end at statement boundary or comma-separated CONST list.
            if (!Check(TokenKind::Comma) && !IsStatementEnd(Peek().kind) && !Check(TokenKind::Eof)) {
                sink.Error("unexpected token after CONST expression", Peek().location);
                while (!Check(TokenKind::Comma) && !IsStatementEnd(Peek().kind) && !Check(TokenKind::Eof)) {
                    Advance();
                }
            }
            return stmt;
        };

        std::unique_ptr<ConstStmt> first = parseOneConst();
        if (!Match(TokenKind::Comma)) {
            return first;
        }

        auto block = std::make_unique<BlockStmt>();
        block->location = start.location;
        block->body.push_back(std::move(first));

        do {
            block->body.push_back(parseOneConst());
        } while (Match(TokenKind::Comma));

        return block;
    }

    inline StmtPtr Parser::ParseDefType() {
        Token start = Advance();
        auto stmt = std::make_unique<DefTypeStmt>();
        stmt->location = start.location;

        switch (start.kind) {
        case TokenKind::KwDefInt:
            stmt->typeKind = TypeRef::Kind::Integer;
            break;
        case TokenKind::KwDefSng:
            stmt->typeKind = TypeRef::Kind::Single;
            break;
        case TokenKind::KwDefDbl:
            stmt->typeKind = TypeRef::Kind::Double;
            break;
        case TokenKind::KwDefLng:
            stmt->typeKind = TypeRef::Kind::Long;
            break;
        case TokenKind::KwDefStr:
            stmt->typeKind = TypeRef::Kind::String;
            break;
        default:
            stmt->typeKind = TypeRef::Kind::Single;
            break;
        }

        auto parseLetter = [this]() -> std::optional<char> {
            if (!Check(TokenKind::Identifier)) {
                sink.Error("expected letter in DEF type range", Peek().location);
                return std::nullopt;
            }
            Token tok = Advance();
            if (tok.text.empty()) {
                sink.Error("expected letter in DEF type range", tok.location);
                return std::nullopt;
            }
            char letter = QBX::String::ToUpper(tok.text[0]);
            if (letter < 'A' || letter > 'Z') {
                sink.Error("expected A-Z letter in DEF type range", tok.location);
                return std::nullopt;
            }
            return letter;
        };

        do {
            std::optional<char> first = parseLetter();
            if (!first) {
                return stmt;
            }
            char last = *first;
            if (Match(TokenKind::Minus)) {
                std::optional<char> second = parseLetter();
                if (second) {
                    last = *second;
                }
            }
            stmt->ranges.push_back({*first, last});
        } while (Match(TokenKind::Comma));

        return stmt;
    }

    inline StmtPtr Parser::ParseIf() {
        Token start = Advance();
        auto stmt = std::make_unique<IfStmt>();
        stmt->location = start.location;

        auto isEndIf = [this]() -> bool {
            return (Check(TokenKind::KwEnd) && Peek2().kind == TokenKind::KwIf) ||
                   (Check(TokenKind::KwExtBuiltin) && QBX::String::ToUpper(Peek().text) == Keyword::K_ENDIF);
        };

        auto parseIfBlockUntilBoundary = [this, &isEndIf]() -> StmtPtr {
            auto block = std::make_unique<BlockStmt>();
            block->location = Peek().location;
            SkipNewlines();
            while (!Check(TokenKind::Eof) && !Check(TokenKind::KwElseIf) && !Check(TokenKind::KwElse) && !isEndIf()) {
                StmtPtr s = ParseStatement();
                if (s) {
                    block->body.push_back(std::move(s));
                } else {
                    SyncToNextStatement();
                }
                SkipNewlines();
            }
            return block;
        };

        IfBranch branch;
        branch.condition = ParseExpr();
        if (Check(TokenKind::KwThen))
            Advance();

        if (Check(TokenKind::Newline) && Peek().text == Keyword::K_REM) {
            auto remBlock = std::make_unique<BlockStmt>();
            remBlock->location = Peek().location;
            Advance();
            branch.body = std::move(remBlock);
            stmt->branches.push_back(std::move(branch));
        } else if (Check(TokenKind::Newline) || Check(TokenKind::Eof)) {
            SkipNewlines();
            branch.body = parseIfBlockUntilBoundary();
            stmt->branches.push_back(std::move(branch));

            while (Match(TokenKind::KwElseIf)) {
                IfBranch elseifBranch;
                elseifBranch.condition = ParseExpr();
                if (Match(TokenKind::KwThen)) {
                    // Accept optional THEN for multiline ELSEIF, matching IF parser behavior.
                }
                SkipNewlines();
                elseifBranch.body = parseIfBlockUntilBoundary();
                stmt->branches.push_back(std::move(elseifBranch));
            }

            if (Match(TokenKind::KwElse)) {
                IfBranch elseBranch;
                SkipNewlines();
                auto elseBody = std::make_unique<BlockStmt>();
                elseBody->location = Peek().location;
                while (!Check(TokenKind::Eof) && !isEndIf()) {
                    StmtPtr s = ParseStatement();
                    if (s) {
                        elseBody->body.push_back(std::move(s));
                    } else {
                        SyncToNextStatement();
                    }
                    SkipNewlines();
                }
                elseBranch.body = std::move(elseBody);
                stmt->branches.push_back(std::move(elseBranch));
            }

            if (Match(TokenKind::KwEnd)) {
                Expect(TokenKind::KwIf, "expected IF after END");
            } else if (Check(TokenKind::KwExtBuiltin) && QBX::String::ToUpper(Peek().text) == Keyword::K_ENDIF) {
                Advance();
            } else {
                sink.Error("Unterminated IF block: expected END IF or ENDIF", Peek().location);
            }
        } else {
            auto oneLine = std::make_unique<BlockStmt>();
            oneLine->location = start.location;
            while (Match(TokenKind::Colon)) {
                // Allow a leading colon after THEN (IF cond THEN : stmt).
            }
            while (!Check(TokenKind::Eof) && !Check(TokenKind::Newline) && !Check(TokenKind::KwElse)) {
                if (Check(TokenKind::IntegerLiteral)) {
                    Token lineTok = Advance();
                    auto g = std::make_unique<GotoStmt>();
                    g->location = lineTok.location;
                    g->label = lineTok.text;
                    oneLine->body.push_back(std::move(g));
                } else {
                    StmtPtr s = ParseStatement();
                    if (s)
                        oneLine->body.push_back(std::move(s));
                }
                if (!Match(TokenKind::Colon)) {
                    break;
                }
                while (Match(TokenKind::Colon)) {
                }
            }
            branch.body = std::move(oneLine);
            stmt->branches.push_back(std::move(branch));
            stmt->hasSingleLineForm = true;
            // Single-line ELSE clause: IF cond THEN stmt1 ELSE stmt2
            if (Match(TokenKind::KwElse)) {
                IfBranch elseBranch;
                auto elseBody = std::make_unique<BlockStmt>();
                elseBody->location = Peek().location;
                while (Match(TokenKind::Colon)) {
                    // Allow a leading colon after ELSE.
                }
                while (!Check(TokenKind::Eof) && !Check(TokenKind::Newline)) {
                    if (Check(TokenKind::IntegerLiteral)) {
                        Token lineTok = Advance();
                        auto g = std::make_unique<GotoStmt>();
                        g->location = lineTok.location;
                        g->label = lineTok.text;
                        elseBody->body.push_back(std::move(g));
                    } else {
                        StmtPtr es = ParseStatement();
                        if (es) {
                            elseBody->body.push_back(std::move(es));
                        }
                    }
                    if (!Match(TokenKind::Colon)) {
                        break;
                    }
                    while (Match(TokenKind::Colon)) {
                    }
                }
                elseBranch.body = std::move(elseBody);
                stmt->branches.push_back(std::move(elseBranch));
            }
        }

        return stmt;
    }

    inline StmtPtr Parser::ParseSelect() {
        Token start = Advance();
        auto stmt = std::make_unique<SelectStmt>();
        stmt->location = start.location;

        if (Check(TokenKind::KwExtBuiltin) && QBX::String::ToUpper(Peek().text) == Keyword::K_EVERYCASE) {
            Advance();
            stmt->everyCase = true;
        } else {
            Expect(TokenKind::KwCase, "expected CASE after SELECT");
        }
        stmt->testExpr = ParseExpr();
        SkipNewlines();

        while (!Check(TokenKind::Eof) && !(Check(TokenKind::KwEnd) && Peek2().kind == TokenKind::KwSelect)) {
            if (!Match(TokenKind::KwCase)) {
                sink.Error("expected CASE or END SELECT in SELECT block", Peek().location);
                SyncToNextStatement();
                continue;
            }

            CaseClause clause;
            if (!Match(TokenKind::KwElse)) {
                do {
                    CaseClause::Range range;

                    if (Match(TokenKind::KwIs)) {
                        range.isIs = true;
                        Token op = Peek();
                        if (Check(TokenKind::Eq) || Check(TokenKind::NotEq) || Check(TokenKind::Lt) || Check(TokenKind::LtEq) || Check(TokenKind::Gt) ||
                            Check(TokenKind::GtEq)) {
                            range.isOp = Advance().kind;
                        } else {
                            sink.Error("expected relational operator after CASE IS", op.location);
                        }
                        range.low = ParseExpr();
                    } else {
                        range.low = ParseExpr();
                        if (Match(TokenKind::KwTo)) {
                            range.high = ParseExpr();
                        }
                    }

                    clause.ranges.push_back(std::move(range));
                } while (Match(TokenKind::Comma));
            }

            SkipNewlines();
            auto body = std::make_unique<BlockStmt>();
            body->location = Peek().location;

            while (!Check(TokenKind::Eof) && !Check(TokenKind::KwCase) && !(Check(TokenKind::KwEnd) && Peek2().kind == TokenKind::KwSelect)) {
                StmtPtr s = ParseStatement();
                if (s) {
                    body->body.push_back(std::move(s));
                } else {
                    SyncToNextStatement();
                }
                SkipNewlines();
            }

            clause.body = std::move(body);
            stmt->cases.push_back(std::move(clause));
        }

        if (!Match(TokenKind::KwEnd)) {
            sink.Error("expected END SELECT", Peek().location);
            return stmt;
        }
        Expect(TokenKind::KwSelect, "expected SELECT after END");
        return stmt;
    }

    inline StmtPtr Parser::ParseFor() {
        Token start = Advance();
        auto stmt = std::make_unique<ForStmt>();
        stmt->location = start.location;
        if (Check(TokenKind::Identifier) || Check(TokenKind::FunctionIdent)) {
            stmt->var = Advance().text;
        } else {
            sink.Error("expected loop variable", Peek().location);
        }
        Expect(TokenKind::Eq, "expected '=' in FOR");
        stmt->start = ParseExpr();
        Expect(TokenKind::KwTo, "expected TO in FOR");
        stmt->limit = ParseExpr();
        if (Match(TokenKind::KwStep))
            stmt->step = ParseExpr();
        SkipNewlines();
        stmt->body = ParseForBody(stmt->var);
        return stmt;
    }

    inline StmtPtr Parser::ParseForBody(const std::string &loopVar) {
        auto block = std::make_unique<BlockStmt>();
        block->location = Peek().location;

        SkipNewlines();
        while (!Check(TokenKind::Eof) && !Check(TokenKind::KwNext)) {
            StmtPtr stmt = ParseStatement();
            if (stmt) {
                block->body.push_back(std::move(stmt));
                if (!pendingNextVars.empty() && pendingNextVars.back() == loopVar) {
                    pendingNextVars.pop_back();
                    break;
                }
            } else {
                SyncToNextStatement();
            }
            SkipNewlines();
        }

        if (Match(TokenKind::KwNext)) {
            if (Check(TokenKind::Identifier) || Check(TokenKind::FunctionIdent)) {
                std::vector<std::string> nextVars;
                do {
                    nextVars.push_back(Advance().text);
                } while (Match(TokenKind::Comma));

                if (!nextVars.empty()) {
                    // The first variable closes the current loop; any remaining close outer loops.
                    // Push the outer variables in reverse order so the immediate outer is on top.
                    for (std::size_t i = nextVars.size() - 1; i > 0; --i) {
                        pendingNextVars.push_back(nextVars[i]);
                    }
                }
            }
        }

        return block;
    }

    inline StmtPtr Parser::ParseDo() {
        Token start = Advance();
        auto stmt = std::make_unique<DoLoopStmt>();
        stmt->location = start.location;
        if (Match(TokenKind::KwWhile)) {
            stmt->preCondition = ParseExpr();
            stmt->preIsWhile = true;
        } else if (Match(TokenKind::KwUntil)) {
            stmt->preCondition = ParseExpr();
            stmt->preIsWhile = false;
        }
        SkipNewlines();
        stmt->body = ParseBlock(TokenKind::KwLoop, TokenKind::Eof);
        Match(TokenKind::KwLoop);
        if (Match(TokenKind::KwWhile)) {
            stmt->postCondition = ParseExpr();
            stmt->postIsWhile = true;
        } else if (Match(TokenKind::KwUntil)) {
            stmt->postCondition = ParseExpr();
            stmt->postIsWhile = false;
        }
        return stmt;
    }

    inline StmtPtr Parser::ParseWhile() {
        Token start = Advance();
        auto stmt = std::make_unique<WhileStmt>();
        stmt->location = start.location;
        stmt->condition = ParseExpr();
        SkipNewlines();
        stmt->body = ParseBlock(TokenKind::KwWend, TokenKind::Eof);
        Match(TokenKind::KwWend);
        return stmt;
    }

    inline StmtPtr Parser::ParseSub() {
        Token start = Advance();
        auto stmt = std::make_unique<SubDefStmt>();
        stmt->location = start.location;

        Token nameTok = Peek();
        if (IsNameToken(nameTok)) {
            stmt->name = ParseDottedName(Advance());
            stmt->name = std::string(StripTypeSuffix(stmt->name));
        } else {
            sink.Error("expected SUB name", nameTok.location);
        }

        if (Match(TokenKind::LParen)) {
            stmt->params = ParseParamList();
            Expect(TokenKind::RParen, "expected ')' after SUB params");
        }

        if (Match(TokenKind::KwStatic)) {
            stmt->isStatic = true;
        }

        SkipNewlines();
        auto body = std::make_unique<BlockStmt>();
        body->location = Peek().location;
        while (!Check(TokenKind::Eof)) {
            if (Check(TokenKind::KwEnd) && Peek2().kind == TokenKind::KwSub) {
                Advance(); // consume END
                break;
            }
            StmtPtr s = ParseStatement();
            if (s) {
                body->body.push_back(std::move(s));
            } else {
                SyncToNextStatement();
            }
            SkipNewlines();
        }
        Expect(TokenKind::KwSub, "expected SUB after END");
        stmt->body = std::move(body);
        return stmt;
    }

    inline StmtPtr Parser::ParseFunction() {
        Token start = Advance();
        auto stmt = std::make_unique<FunctionDefStmt>();
        stmt->location = start.location;

        Token nameTok = Peek();
        if (IsNameToken(nameTok)) {
            stmt->name = ParseDottedName(Advance());
        } else {
            sink.Error("expected FUNCTION name", nameTok.location);
        }

        if (Match(TokenKind::LParen)) {
            stmt->params = ParseParamList();
            Expect(TokenKind::RParen, "expected ')' after FUNCTION params");
        }

        auto maybeConsumeByRefByVal = [this](bool &byRefOut, bool &byValOut) {
            if (Check(TokenKind::KwByRef)) {
                Advance();
                byRefOut = true;
            } else if (Check(TokenKind::KwByVal)) {
                Advance();
                byValOut = true;
            }
        };

        bool ignoredByValReturn = false;
        maybeConsumeByRefByVal(stmt->returnByRef, ignoredByValReturn);
        (void)ignoredByValReturn;

        std::shared_ptr<TypeRef> suffixType = TypeRefFromSuffix(stmt->name);
        std::optional<TypeRef> rt = ParseOptionalAs();
        if (rt.has_value()) {
            stmt->returnType = rt.value();
        } else if (suffixType) {
            stmt->returnType = *suffixType;
        }
        stmt->name = std::string(StripTypeSuffix(stmt->name));

        if (Match(TokenKind::KwStatic)) {
            stmt->isStatic = true;
        }

        SkipNewlines();
        auto body = std::make_unique<BlockStmt>();
        body->location = Peek().location;
        while (!Check(TokenKind::Eof)) {
            if (Check(TokenKind::KwEnd) && Peek2().kind == TokenKind::KwFunction) {
                Advance(); // consume END
                break;
            }
            StmtPtr s = ParseStatement();
            if (s) {
                body->body.push_back(std::move(s));
            } else {
                SyncToNextStatement();
            }
            SkipNewlines();
        }
        Expect(TokenKind::KwFunction, "expected FUNCTION after END");
        stmt->body = std::move(body);
        return stmt;
    }

    inline StmtPtr Parser::ParseDef() {
        Advance(); // consume DEF

        if (Match(TokenKind::KwSeg)) {
            return ParseDefSeg();
        }

        return ParseDefFn();
    }

    inline StmtPtr Parser::ParseDefSeg() {
        auto stmt = std::make_unique<DefSegStmt>();
        stmt->location = previous.location;
        if (Match(TokenKind::Eq) || (!IsStatementEnd(Peek().kind) && !Check(TokenKind::Eof))) {
            stmt->segment = ParseExpr();
        }
        return stmt;
    }

    inline StmtPtr Parser::ParseDefFn() {
        auto stmt = std::make_unique<FunctionDefStmt>();
        stmt->location = current.location;
        stmt->isDefFn = true;

        Token nameTok = Peek();
        if (IsNameToken(nameTok)) {
            stmt->name = ParseDottedName(Advance());
        } else {
            sink.Error("expected DEF FN name", nameTok.location);
        }

        std::string nameUpper = QBX::String::ToUpper(stmt->name);
        if (nameUpper.size() < 2 || nameUpper.substr(0, 2) != Keyword::K_FN) {
            sink.Error("DEF FN function name must begin with 'FN'", nameTok.location);
        }

        if (Match(TokenKind::LParen)) {
            stmt->params = ParseParamList();
            Expect(TokenKind::RParen, "expected ')' after DEF FN params");
        }

        // Optional return type: either the name suffix or an explicit AS <type> clause.
        std::shared_ptr<TypeRef> suffixType = TypeRefFromSuffix(stmt->name);
        std::optional<TypeRef> rt = ParseOptionalAs();
        if (rt.has_value()) {
            stmt->returnType = rt.value();
        } else if (suffixType) {
            stmt->returnType = *suffixType;
        }

        // DEF FN arguments are passed by value by default (MS PDS/QBX behavior).
        for (ParamDecl &param : stmt->params) {
            if (param.isArray) {
                // Arrays are still passed by reference, just like for SUB/FUNCTION.
                param.byVal = false;
            } else if (!param.byRef) {
                param.byVal = true;
            }
        }

        auto body = std::make_unique<BlockStmt>();
        body->location = Peek().location;

        if (Match(TokenKind::Eq)) {
            // Single-line form: DEF FNname[(params)] [AS type] = expression
            auto assign = std::make_unique<AssignStmt>();
            assign->location = nameTok.location;
            auto lvalue = std::make_unique<VariableExpr>();
            lvalue->location = nameTok.location;
            lvalue->name = stmt->name;
            lvalue->tokenKind = nameTok.kind;
            lvalue->builtinId = nameTok.builtinId;
            assign->lvalue = std::move(lvalue);
            assign->rvalue = ParseExpr();
            body->body.push_back(std::move(assign));
        } else {
            // Multi-line form: body ... END DEF
            SkipNewlines();
            body.reset(dynamic_cast<BlockStmt *>(ParseBlock(TokenKind::KwEnd).release()));
            if (Check(TokenKind::KwEnd) && Peek2().kind == TokenKind::KwDef) {
                Advance(); // consume END
                Expect(TokenKind::KwDef, "expected DEF after END");
            } else {
                sink.Error("expected END DEF", Peek().location);
            }
        }

        stmt->body = std::move(body);
        return stmt;
    }

    inline StmtPtr Parser::ParseDeclare() {
        Token start = Advance();

        auto parseOneDeclareProc = [&](bool isSub, const std::string &libraryName, bool isStaticLib = false, bool isDynamicLib = false,
                                       bool isCustomTypeLib = false, bool isLibraryBlock = false) -> StmtPtr {
            auto proc = std::make_unique<DeclareStmt>();
            proc->location = Peek().location;
            proc->isSub = isSub;
            proc->lib = libraryName;
            proc->isStaticLib = isStaticLib;
            proc->isDynamicLib = isDynamicLib;
            proc->isCustomTypeLib = isCustomTypeLib;
            proc->isLibraryBlock = isLibraryBlock;

            if (IsNameToken(Peek())) {
                proc->name = ParseDottedName(Advance());
            } else {
                sink.Error("expected declared procedure name", Peek().location);
                return nullptr;
            }

            bool parsingAttrs = true;
            while (parsingAttrs) {
                if (Match(TokenKind::KwCdecl)) {
                    proc->isCdecl = true;
                    continue;
                }

                if (Match(TokenKind::KwAlias)) {
                    if (Check(TokenKind::StringLiteral)) {
                        proc->alias = Advance().text;
                    } else if (IsNameToken(Peek())) {
                        proc->alias = Advance().text;
                    } else {
                        sink.Error("expected string literal or identifier after ALIAS", Peek().location);
                        return nullptr;
                    }
                    continue;
                }

                if (Match(TokenKind::KwLibrary)) {
                    Token libTok = Expect(TokenKind::StringLiteral, "expected string literal after LIBRARY");
                    proc->lib = libTok.text;
                    continue;
                }

                parsingAttrs = false;
            }

            if (Match(TokenKind::LParen)) {
                proc->params = ParseParamList();
                Expect(TokenKind::RParen, "expected ')' after DECLARE params");
            }

            if (!proc->isSub) {
                std::optional<TypeRef> rt = ParseOptionalAs();
                if (rt.has_value()) {
                    proc->returnType = rt.value();
                } else if (std::shared_ptr<TypeRef> suffixType = TypeRefFromSuffix(proc->name)) {
                    proc->returnType = *suffixType;
                }
                proc->name = std::string(StripTypeSuffix(proc->name));
            }

            return proc;
        };

        // DECLARE [STATIC|DYNAMIC|CUSTOMTYPE] LIBRARY ["name"] ... END DECLARE block
        bool staticLib = false;
        bool dynamicLib = false;
        bool customTypeLib = false;
        auto isDynamicKeyword = [&]() -> bool {
            return (IsNameToken(Peek()) && QBX::String::ToUpper(Peek().text) == Keyword::K_DYNAMIC) || Check(TokenKind::KwExtDynamic);
        };
        if (Check(TokenKind::KwStatic) || isDynamicKeyword() || Check(TokenKind::KwCustomType) || Check(TokenKind::KwLibrary)) {
            if (Match(TokenKind::KwStatic)) {
                staticLib = true;
            } else if (isDynamicKeyword()) {
                if (Check(TokenKind::KwExtDynamic)) {
                    Advance();
                } else {
                    Advance();
                }
                dynamicLib = true;
            } else if (Match(TokenKind::KwCustomType)) {
                dynamicLib = true;
                customTypeLib = true;
            }

            if (!Match(TokenKind::KwLibrary)) {
                sink.Error("expected LIBRARY after DECLARE", Peek().location);
                return nullptr;
            }

            std::string libraryName;
            if (Check(TokenKind::StringLiteral)) {
                libraryName = Advance().text;
                while (Match(TokenKind::Comma)) {
                    // Multi-library headers are allowed; we keep the first for now.
                    (void)Expect(TokenKind::StringLiteral, "expected string literal in library list");
                }
            }

            auto block = std::make_unique<BlockStmt>();
            block->location = start.location;
            SkipNewlines();

            while (!Check(TokenKind::Eof)) {
                if (Match(TokenKind::KwEnd)) {
                    Expect(TokenKind::KwDeclare, "expected DECLARE after END");
                    return block;
                }

                bool isSub = false;
                if (Match(TokenKind::KwSub)) {
                    isSub = true;
                } else if (Match(TokenKind::KwFunction)) {
                    isSub = false;
                } else {
                    sink.Error("expected SUB or FUNCTION inside DECLARE LIBRARY", Peek().location);
                    SyncToNextStatement();
                    SkipNewlines();
                    continue;
                }

                StmtPtr procStmt = parseOneDeclareProc(isSub, libraryName, staticLib, dynamicLib, customTypeLib, true);
                if (procStmt) {
                    block->body.push_back(std::move(procStmt));
                }

                while (!Check(TokenKind::Eof) && !IsStatementEnd(Peek().kind)) {
                    Advance();
                }
                SkipNewlines();
            }

            sink.Error("expected END DECLARE", Peek().location);
            return block;
        }

        // Single-line DECLARE SUB/FUNCTION ...
        bool isSub = false;
        if (Match(TokenKind::KwSub)) {
            isSub = true;
        } else if (Match(TokenKind::KwFunction)) {
            isSub = false;
        } else {
            sink.Error("expected SUB or FUNCTION after DECLARE", Peek().location);
            return nullptr;
        }

        return parseOneDeclareProc(isSub, "", false, false, false, false);
    }

    inline StmtPtr Parser::ParseTypeDef() {
        Token start = Advance();
        auto stmt = std::make_unique<TypeDefStmt>();
        stmt->location = start.location;

        Token nameTok = Peek();
        if (IsNameToken(nameTok)) {
            stmt->name = Advance().text;
        } else if (nameTok.IsKeyword() || nameTok.IsExt() || nameTok.kind == TokenKind::KwExtBuiltin) {
            sink.Error("Identifier '" + Advance().text + "' is a reserved keyword", nameTok.location);
        } else {
            sink.Error("expected TYPE name", nameTok.location);
        }

        // Optional packing modifier: TYPE Foo _ALIGNED / TYPE Foo _PACKED
        if (Match(TokenKind::KwExtAligned)) {
            stmt->packing = TypePacking::Aligned;
        } else if (Match(TokenKind::KwExtPacked)) {
            stmt->packing = TypePacking::Packed;
        }

        // Helper: parse one array subscript list into a TypeField's dimensions.

        auto parseFieldDims = [this](TypeField &fld) {
            if (Match(TokenKind::LParen)) {
                if (Check(TokenKind::RParen)) {
                    TypeField::DimensionSpec dim{};
                    dim.unspecified = true;
                    fld.dimensions.push_back(std::move(dim));
                } else {
                    do {
                        TypeField::DimensionSpec dim{};
                        dim.lowerExpr = ParseExpr();

                        if (Match(TokenKind::KwTo)) {
                            dim.lowerExplicit = true;
                            dim.upperExpr = ParseExpr();
                        } else {
                            dim.lowerExplicit = false;
                            dim.upperExpr = std::move(dim.lowerExpr);
                            dim.lowerExpr = nullptr;
                        }

                        fld.dimensions.push_back(std::move(dim));
                    } while (Match(TokenKind::Comma));
                }
                Expect(TokenKind::RParen, "expected ')' in TYPE field array declarator");
            }
        };

        auto parseFieldModifier = [&](TypeField &fld) {
            while (true) {
                if (Match(TokenKind::KwExtDynamic)) {
                    fld.isDynamic = true;
                    continue;
                }
                if (Match(TokenKind::KwExtStatic)) {
                    fld.isStatic = true;
                    continue;
                }
                break;
            }
        };

        SkipNewlines();
        while (!Check(TokenKind::Eof) && !Check(TokenKind::KwEnd)) {
            // Support "AS type field1(dims), field2(dims)" AS-list form (QB64-PE 4.5+)
            if (Match(TokenKind::KwAs)) {
                std::optional<TypeRef> sharedType = ParseTypeRef();
                do {
                    TypeField field;
                    field.location = Peek().location;
                    parseFieldModifier(field);
                    // QB64-PE allows keywords as TYPE member names (.name, .width, .color);
                    // members are always reached through '.', and emit as mbr_<name>.
                    if (!Check(TokenKind::Identifier) && !Check(TokenKind::FunctionIdent) &&
                        !(Peek().IsKeyword() || Peek().IsExt() || Check(TokenKind::KwExtBuiltin))) {
                        {
                            sink.Error("expected TYPE field name after AS type", Peek().location);
                        }
                        break;
                    }
                    field.name = Advance().text;
                    parseFieldDims(field);
                    parseFieldModifier(field);
                    if (sharedType.has_value()) {
                        field.type = sharedType.value();
                    }
                    stmt->fields.push_back(std::move(field));
                } while (Match(TokenKind::Comma));
                while (!Check(TokenKind::Eof) && !IsStatementEnd(Peek().kind) && !Check(TokenKind::KwEnd)) {
                    Advance();
                }
                SkipNewlines();
                continue;
            }

            TypeField field;
            field.location = Peek().location;
            parseFieldModifier(field);

            if (!Check(TokenKind::Identifier) && !Check(TokenKind::FunctionIdent) &&
                !(Peek().IsKeyword() || Peek().IsExt() || Check(TokenKind::KwExtBuiltin))) {
                {
                    sink.Error("expected TYPE field name", Peek().location);
                }
                SyncToNextStatement();
                continue;
            }

            field.name = Advance().text;
            parseFieldDims(field);
            parseFieldModifier(field);

            std::optional<TypeRef> ft = ParseOptionalAs();
            if (ft.has_value()) {
                field.type = ft.value();
            } else {
                sink.Error("expected AS type in TYPE field declaration", Peek().location);
            }

            stmt->fields.push_back(std::move(field));

            while (!Check(TokenKind::Eof) && !IsStatementEnd(Peek().kind) && !Check(TokenKind::KwEnd)) {
                Advance();
            }
            SkipNewlines();
        }

        if (!Match(TokenKind::KwEnd)) {
            sink.Error("expected END TYPE", Peek().location);
            return stmt;
        }
        Expect(TokenKind::KwType, "expected TYPE after END");
        return stmt;
    }

    inline StmtPtr Parser::ParseEnumDef() {
        Token start = Advance();
        auto stmt = std::make_unique<EnumDefStmt>();
        stmt->location = start.location;

        Token nameTok = Peek();
        if (IsNameToken(nameTok) || nameTok.kind == TokenKind::KwExtBuiltin) {
            stmt->name = Advance().text;
        } else {
            sink.Error("expected enum name after _ENUM", nameTok.location);
        }

        std::optional<TypeRef> asType = ParseOptionalAs();
        if (asType.has_value()) {
            stmt->underlyingType = *asType;
        } else {
            stmt->underlyingType = *BuiltinType::Long();
        }

        while (!Check(TokenKind::Eof) && !IsStatementEnd(Peek().kind) && !Check(TokenKind::KwEnd)) {
            Advance();
        }
        SkipNewlines();

        while (!Check(TokenKind::Eof) && !Check(TokenKind::KwEnd)) {
            if (Check(TokenKind::Newline) || Check(TokenKind::Colon)) {
                Advance();
                SkipNewlines();
                continue;
            }

            Token memNameTok = Peek();
            if (!IsNameToken(memNameTok) && memNameTok.kind != TokenKind::KwExtBuiltin) {
                sink.Error("expected enum member name", memNameTok.location);
                SyncToNextStatement();
                continue;
            }

            EnumMember member;
            member.location = memNameTok.location;
            member.name = Advance().text;

            if (HasTypeSuffix(member.name)) {
                sink.Error("Enum member cannot have a type suffix", member.location);
            }
            if (Check(TokenKind::Percent) || Check(TokenKind::Ampersand) || Check(TokenKind::Bang) || Check(TokenKind::Hash)) {
                sink.Error("Enum member cannot have a type suffix", Peek().location);
                Advance();
            }

            if (Match(TokenKind::Eq)) {
                member.valueExpr = ParseExpr();
                if (!member.valueExpr) {
                    sink.Error("expected expression after '=' in enum member", Peek().location);
                }
            }

            stmt->members.push_back(std::move(member));

            if (Match(TokenKind::Comma)) {
                continue;
            }

            while (!Check(TokenKind::Eof) && !IsStatementEnd(Peek().kind) && !Check(TokenKind::KwEnd)) {
                Advance();
            }
            SkipNewlines();
        }

        if (!Match(TokenKind::KwEnd)) {
            sink.Error("expected END _ENUM", Peek().location);
            return stmt;
        }
        Expect(TokenKind::KwExtEnum, "expected _ENUM after END");
        return stmt;
    }

    inline StmtPtr Parser::ParseDraw() {
        Token start = Advance();
        auto stmt = std::make_unique<DrawStmt>();
        stmt->location = start.location;

        stmt->command = ParseExpr();
        if (!stmt->command) {
            sink.Error("expected string expression after DRAW", Peek().location);
        }

        return stmt;
    }

    inline StmtPtr Parser::ParsePrint() {
        Token start = Advance();
        auto stmt = std::make_unique<PrintStmt>();
        stmt->location = start.location;
        if (start.kind == TokenKind::KwLprint) {
            stmt->isLprint = true;
        } else if (start.kind == TokenKind::KwExtEcho) {
            stmt->isEcho = true;
        }

        auto isPrintExprStart = [&](TokenKind kind) {
            if (kind == TokenKind::IntegerLiteral || kind == TokenKind::FloatLiteral || kind == TokenKind::StringLiteral || kind == TokenKind::Identifier ||
                kind == TokenKind::FunctionIdent || kind == TokenKind::LParen || kind == TokenKind::Plus || kind == TokenKind::Minus ||
                kind == TokenKind::KwNot) {
                return true;
            }
            return kind >= TokenKind::KwExtAndAlso && kind <= TokenKind::KwExtReserved;
        };

        if (Match(TokenKind::Hash)) {
            if (stmt->isEcho) {
                sink.Error("file number is not permitted with '_ECHO'", start.location);
            }
            stmt->fileNum = ParseExpr();
            if (!Match(TokenKind::Comma) && !Match(TokenKind::Semicolon)) {
                sink.Error("expected ',' or ';' after PRINT file number", Peek().location);
            }
        }

        if (Match(TokenKind::KwUsing)) {
            stmt->isUsing = true;
            stmt->usingFmt = ParseExpr();
            if (!Match(TokenKind::Semicolon)) {
                sink.Error("expected ';' after " + std::string(stmt->isEcho ? "_ECHO" : "PRINT") + " USING format", Peek().location);
            }
        }

        while (!Check(TokenKind::Eof) && !IsStatementEnd(Peek().kind)) {
            PrintItem item;

            if (Match(TokenKind::Comma)) {
                item.sep = PrintItem::Separator::Comma;
                stmt->items.push_back(std::move(item));
                continue;
            }

            if (Match(TokenKind::Semicolon)) {
                item.sep = PrintItem::Separator::Semicolon;
                stmt->items.push_back(std::move(item));
                continue;
            }

            item.expr = ParseExpr();

            if (Match(TokenKind::Comma)) {
                item.sep = PrintItem::Separator::Comma;
            } else if (Match(TokenKind::Semicolon)) {
                item.sep = PrintItem::Separator::Semicolon;
            } else if (isPrintExprStart(Peek().kind)) {
                // QB64 auto-inserts ';' between adjacent printable expressions.
                item.sep = PrintItem::Separator::Semicolon;
            }

            stmt->items.push_back(std::move(item));
            if (stmt->items.back().sep == PrintItem::Separator::None)
                break;
        }
        return stmt;
    }

    inline StmtPtr Parser::ParseWrite() {
        Token start = Advance();
        auto stmt = std::make_unique<PrintStmt>();
        stmt->location = start.location;
        stmt->isWrite = true;

        auto isWriteExprStart = [&](TokenKind kind) {
            if (kind == TokenKind::IntegerLiteral || kind == TokenKind::FloatLiteral || kind == TokenKind::StringLiteral || kind == TokenKind::Identifier ||
                kind == TokenKind::FunctionIdent || kind == TokenKind::LParen || kind == TokenKind::Plus || kind == TokenKind::Minus ||
                kind == TokenKind::KwNot) {
                return true;
            }
            return kind >= TokenKind::KwExtAndAlso && kind <= TokenKind::KwExtReserved;
        };

        if (Match(TokenKind::Hash)) {
            stmt->fileNum = ParseExpr();
            if (!Match(TokenKind::Comma)) {
                sink.Error("expected ',' after WRITE file number", Peek().location);
            }
        }

        while (!Check(TokenKind::Eof) && !IsStatementEnd(Peek().kind)) {
            PrintItem item;

            if (Match(TokenKind::Comma)) {
                item.sep = PrintItem::Separator::Comma;
                stmt->items.push_back(std::move(item));
                continue;
            }

            if (Match(TokenKind::Semicolon)) {
                item.sep = PrintItem::Separator::Semicolon;
                stmt->items.push_back(std::move(item));
                continue;
            }

            item.expr = ParseExpr();

            if (Match(TokenKind::Comma)) {
                item.sep = PrintItem::Separator::Comma;
            } else if (Match(TokenKind::Semicolon)) {
                item.sep = PrintItem::Separator::Semicolon;
            } else if (isWriteExprStart(Peek().kind)) {
                item.sep = PrintItem::Separator::Semicolon;
            }

            stmt->items.push_back(std::move(item));
            if (stmt->items.back().sep == PrintItem::Separator::None)
                break;
        }
        return stmt;
    }

    inline StmtPtr Parser::ParseSeek() {
        Token start = Advance();
        auto stmt = std::make_unique<CallStmt>();
        stmt->location = start.location;
        stmt->name = KeywordName(TokenKind::KwSeek);
        stmt->kind = start.kind;
        stmt->builtinId = BuiltinId::Seek;

        Match(TokenKind::Hash);
        stmt->args.push_back(ParseExpr());
        if (!Match(TokenKind::Comma)) {
            sink.Error("expected ',' after SEEK file number", Peek().location);
        }
        if (!Check(TokenKind::Eof) && !IsStatementEnd(Peek().kind)) {
            stmt->args.push_back(ParseExpr());
        }
        return stmt;
    }

    inline StmtPtr Parser::ParseIoctl() {
        Token start = Advance();
        auto stmt = std::make_unique<CallStmt>();
        stmt->location = start.location;
        stmt->name = KeywordName(TokenKind::KwIoctl);
        stmt->kind = start.kind;
        stmt->builtinId = BuiltinId::Ioctl;

        Match(TokenKind::Hash);
        stmt->args.push_back(ParseExpr());
        if (!Match(TokenKind::Comma)) {
            sink.Error("expected ',' after IOCTL file number", Peek().location);
        }
        if (!Check(TokenKind::Eof) && !IsStatementEnd(Peek().kind)) {
            stmt->args.push_back(ParseExpr());
        }
        return stmt;
    }

    inline StmtPtr Parser::ParseOut() {
        Token start = Advance();
        auto stmt = std::make_unique<OutStmt>();
        stmt->location = start.location;

        stmt->port = ParseExpr();
        if (Match(TokenKind::Comma)) {
            stmt->data = ParseExpr();
        } else {
            sink.Error("expected comma in OUT", Peek().location);
        }
        return stmt;
    }

    inline StmtPtr Parser::ParseRun() {
        Token start = Advance(); // consume RUN
        auto stmt = std::make_unique<RunStmt>();
        stmt->location = start.location;

        if (Check(TokenKind::Eof) || IsStatementEnd(Peek().kind)) {
            return stmt; // Bare RUN
        }

        if (Check(TokenKind::IntegerLiteral)) {
            // Line number: e.g. RUN 100
            stmt->lineNumber = Advance().text;
            if (Match(TokenKind::Comma)) {
                sink.Error("Command parameters not allowed with line number in RUN", Peek().location);
            }
            return stmt;
        }

        // Program filespec
        stmt->filespec = ParseExpr();
        if (Match(TokenKind::Comma) || (!Check(TokenKind::Eof) && !IsStatementEnd(Peek().kind))) {
            stmt->commandParams = ParseExpr();
        }

        return stmt;
    }

    inline StmtPtr Parser::ParseChain() {
        Token start = Advance(); // consume CHAIN
        auto stmt = std::make_unique<ChainStmt>();
        stmt->location = start.location;

        stmt->moduleName = ParseExpr();
        if (Match(TokenKind::Comma) || (!Check(TokenKind::Eof) && !IsStatementEnd(Peek().kind))) {
            stmt->commandParams = ParseExpr();
        }

        return stmt;
    }

    inline StmtPtr Parser::ParseInput() {
        Token start = Advance();
        auto stmt = std::make_unique<InputStmt>();
        stmt->location = start.location;

        // INPUT [;] ["prompt" {;|,}] target [, target ...]
        // A leading semicolon suppresses the trailing newline after input.
        if (Match(TokenKind::Semicolon)) {
            stmt->suppressNewline = true;
        }

        // File input: INPUT #filenum, target
        if (Match(TokenKind::Hash)) {
            stmt->fileNum = ParseExpr();
            Expect(TokenKind::Comma, "expected ',' after INPUT file number");
        }

        // Optional prompt string for console input.
        if (!stmt->fileNum && Check(TokenKind::StringLiteral)) {
            stmt->prompt = ParseExpr();
            // Consume the prompt separator; semicolon adds a "? " prompt, comma does not.
            if (!Match(TokenKind::Semicolon) && !Match(TokenKind::Comma)) {
                // Prompt may be directly followed by target only in unusual syntax; continue.
            }
        }

        do {
            if (Check(TokenKind::Eof) || Check(TokenKind::Newline) || Check(TokenKind::Colon)) {
                break;
            }
            stmt->targets.push_back(ParseExpr());
        } while (Match(TokenKind::Comma));

        if (stmt->targets.empty()) {
            sink.Error("expected INPUT target", Peek().location);
        }

        return stmt;
    }

    inline StmtPtr Parser::ParseOpen() {
        Token start = Advance();
        auto stmt = std::make_unique<OpenStmt>();
        stmt->location = start.location;

        auto matchLenKeyword = [this]() {
            if ((Check(TokenKind::KwExtBuiltin) && Peek().builtinId == BuiltinId::Len) ||
                ((Check(TokenKind::Identifier) || Check(TokenKind::FunctionIdent)) && QBX::String::ToUpper(Peek().text) == Keyword::K_LEN)) {
                Advance();
                return true;
            }
            return false;
        };

        auto matchKeywordText = [this](std::string_view kw) -> bool {
            if (IsStatementEnd(Peek().kind) || Check(TokenKind::Eof)) {
                return false;
            }
            if (QBX::String::ToUpper(Peek().text) == kw) {
                Advance();
                return true;
            }
            return false;
        };

        if (Check(TokenKind::Newline) || Check(TokenKind::Colon) || Check(TokenKind::Eof)) {
            sink.Error("expected expression in OPEN", Peek().location);
            return stmt;
        }

        auto firstExpr = ParseExpr();

        if (Match(TokenKind::Comma)) {
            // Alternate syntax: OPEN modeStringExpr, [#]fileNum, fileNameExpr [, recLenExpr]
            stmt->legacyModeExpr = std::move(firstExpr);

            Match(TokenKind::Hash);
            stmt->fileNum = ParseExpr();

            if (Match(TokenKind::Comma)) {
                stmt->fileName = ParseExpr();
            } else {
                sink.Error("expected file name after file number in OPEN", Peek().location);
            }

            if (Match(TokenKind::Comma)) {
                stmt->recLen = ParseExpr();
            }
            return stmt;
        }

        // Normal syntax: OPEN fileNameExpr [FOR mode] [ACCESS access] [lock] AS [#]fileNum [LEN=recLen]
        stmt->fileName = std::move(firstExpr);

        if (Match(TokenKind::KwFor)) {
            if (Check(TokenKind::KwInput) || Check(TokenKind::KwOutput) || Check(TokenKind::KwAppend) || Check(TokenKind::KwBinary) ||
                Check(TokenKind::KwRandom)) {
                stmt->mode = Advance().kind;
            } else {
                sink.Error("expected INPUT, OUTPUT, APPEND, RANDOM, or BINARY after FOR", Peek().location);
            }
        }

        // Optional ACCESS {READ | WRITE | READ WRITE}
        if (matchKeywordText(Keyword::K_ACCESS)) {
            if (Match(TokenKind::KwRead)) {
                if (Match(TokenKind::KwWrite)) {
                    stmt->accessMode = OpenStmt::AccessMode::ReadWrite;
                } else {
                    stmt->accessMode = OpenStmt::AccessMode::Read;
                }
            } else if (Match(TokenKind::KwWrite)) {
                stmt->accessMode = OpenStmt::AccessMode::Write;
            } else {
                sink.Error("Expected READ or WRITE after ACCESS in OPEN", Peek().location);
            }
        }

        // Optional locking clause: SHARED | LOCK {READ | WRITE | READ WRITE}
        if (Match(TokenKind::KwShared)) {
            stmt->shareMode = OpenStmt::ShareMode::Shared;
        } else if (Match(TokenKind::KwLock)) {
            if (Match(TokenKind::KwRead)) {
                if (Match(TokenKind::KwWrite)) {
                    stmt->shareMode = OpenStmt::ShareMode::LockReadWrite;
                } else {
                    stmt->shareMode = OpenStmt::ShareMode::LockRead;
                }
            } else if (Match(TokenKind::KwWrite)) {
                stmt->shareMode = OpenStmt::ShareMode::LockWrite;
            } else {
                sink.Error("Expected READ or WRITE after LOCK in OPEN", Peek().location);
            }
        }

        if (!Check(TokenKind::KwAs) && !Check(TokenKind::Eof) && !IsStatementEnd(Peek().kind)) {
            sink.Error("Unexpected token '" + Peek().text + "' before AS in OPEN", Peek().location);
            while (!Check(TokenKind::Eof) && !IsStatementEnd(Peek().kind) && !Check(TokenKind::KwAs)) {
                Advance();
            }
        }

        bool hasAs = Match(TokenKind::KwAs);

        if (hasAs) {
            Match(TokenKind::Hash);
            if (!IsStatementEnd(Peek().kind) && !Check(TokenKind::Eof)) {
                stmt->fileNum = ParseExpr();
            }
        } else {
            sink.Error("expected AS in OPEN", Peek().location);
        }

        if (matchLenKeyword()) {
            Match(TokenKind::Eq);
            if (!IsStatementEnd(Peek().kind) && !Check(TokenKind::Eof)) {
                stmt->recLen = ParseExpr();
            }
        }

        return stmt;
    }

    inline StmtPtr Parser::ParseClose() {
        Token start = Advance();
        auto stmt = std::make_unique<CloseStmt>();
        stmt->location = start.location;

        if (Check(TokenKind::Newline) || Check(TokenKind::Colon) || Check(TokenKind::Eof)) {
            return stmt;
        }

        do {
            Match(TokenKind::Hash);
            if (Check(TokenKind::Newline) || Check(TokenKind::Colon) || Check(TokenKind::Eof)) {
                break;
            }
            stmt->fileNums.push_back(ParseExpr());
        } while (Match(TokenKind::Comma));

        return stmt;
    }

    inline StmtPtr Parser::ParseLine() {
        Token start = Advance();

        if (Match(TokenKind::KwInput)) {
            auto stmt = std::make_unique<InputStmt>();
            stmt->location = start.location;
            stmt->isLineInput = true;

            // LINE INPUT [;] ["prompt" {;|,}] variable$
            if (Match(TokenKind::Semicolon)) {
                stmt->suppressNewline = true;
            }

            if (Match(TokenKind::Hash)) {
                stmt->fileNum = ParseExpr();
                Expect(TokenKind::Comma, "expected ',' after LINE INPUT file number");
            }

            if (!stmt->fileNum && Check(TokenKind::StringLiteral)) {
                stmt->prompt = ParseExpr();
                // Semicolon after prompt keeps the "? " prompt; comma suppresses it.
                if (!Match(TokenKind::Semicolon) && !Match(TokenKind::Comma)) {
                    // Prompt may be directly followed by target only in unusual syntax; continue.
                }
            }

            if (Check(TokenKind::Eof) || Check(TokenKind::Newline) || Check(TokenKind::Colon)) {
                sink.Error("expected LINE INPUT target", Peek().location);
                return stmt;
            }
            stmt->targets.push_back(ParseExpr());
            return stmt;
        }

        if (Check(TokenKind::KwStep) || Check(TokenKind::LParen) || Check(TokenKind::Minus)) {
            return ParseGraphicsLine(start);
        }

        auto stmt = std::make_unique<CallStmt>();
        stmt->location = start.location;
        stmt->name = KeywordName(TokenKind::KwLine);
        stmt->kind = start.kind;
        stmt->builtinId = start.builtinId;
        while (!Check(TokenKind::Eof) && !IsStatementEnd(Peek().kind)) {
            stmt->args.push_back(ParseExpr());
            if (!Match(TokenKind::Comma)) {
                break;
            }
        }
        return stmt;
    }

    inline Coordinate Parser::ParseCoordinate(const char *what) {
        Coordinate coord;
        coord.step = Match(TokenKind::KwStep);
        Expect(TokenKind::LParen, std::string("expected '(' in ") + what);
        coord.x = ParseExpr();
        Expect(TokenKind::Comma, std::string("expected ',' between coordinates in ") + what);
        coord.y = ParseExpr();
        Expect(TokenKind::RParen, std::string("expected ')' in ") + what);
        return coord;
    }

    inline StmtPtr Parser::ParseGraphicsLine(const Token &start) {
        auto stmt = std::make_unique<LineStmt>();
        stmt->location = start.location;

        // LINE [STEP] (x1,y1)-[STEP](x2,y2) [, [color] [, [B|BF|style]]]
        // A leading '-' means the start point is the current graphics cursor;
        // the coordinate that follows is the end point.
        if (Match(TokenKind::Minus)) {
            stmt->startOmitted = true;
        } else {
            stmt->start = ParseCoordinate("LINE start coordinate");
            Expect(TokenKind::Minus, "expected '-' between LINE coordinates");
        }
        stmt->end = ParseCoordinate("LINE end coordinate");

        // Optional color argument; consecutive commas mean the color is omitted.
        if (Match(TokenKind::Comma)) {
            if (!Check(TokenKind::Comma) && !IsStatementEnd(Peek().kind) && !Check(TokenKind::Eof)) {
                stmt->color = ParseExpr();
            }
        }

        // Optional B/BF box flag or numeric line-style pattern.
        if (Match(TokenKind::Comma)) {
            if (!Check(TokenKind::Comma) && !IsStatementEnd(Peek().kind) && !Check(TokenKind::Eof)) {
                if (Check(TokenKind::Identifier) || Check(TokenKind::FunctionIdent)) {
                    std::string upper = QBX::String::ToUpper(Peek().text);
                    if (upper == Keyword::K_B) {
                        stmt->style = LineStmt::Style::Box;
                        Advance();
                    } else if (upper == Keyword::K_BF) {
                        stmt->style = LineStmt::Style::BoxFilled;
                        Advance();
                    } else {
                        stmt->styleExpr = ParseExpr();
                    }
                } else {
                    stmt->styleExpr = ParseExpr();
                }
            }
        }

        // LINE ... , [color], [B|BF], [style] — optional style pattern after B/BF.
        if (Match(TokenKind::Comma)) {
            if (!Check(TokenKind::Comma) && !IsStatementEnd(Peek().kind) && !Check(TokenKind::Eof)) {
                stmt->styleExpr = ParseExpr();
            }
        }
        return stmt;
    }

    inline StmtPtr Parser::ParseCircle() {
        Token start = Advance(); // consume CIRCLE
        auto stmt = std::make_unique<CircleStmt>();
        stmt->location = start.location;
        stmt->center = ParseCoordinate("CIRCLE center");
        Expect(TokenKind::Comma, "expected ',' after CIRCLE center");
        stmt->radius = ParseExpr();

        // CIRCLE (x,y), r [, [color] [, [start] [, [end] [, aspect]]]]
        // Empty slots are indicated by consecutive commas.
        auto parseOptionalField = [this](ExprPtr &field) {
            if (Match(TokenKind::Comma)) {
                if (!Check(TokenKind::Comma) && !IsStatementEnd(Peek().kind) && !Check(TokenKind::Eof)) {
                    field = ParseExpr();
                }
            }
        };
        parseOptionalField(stmt->color);
        parseOptionalField(stmt->startAngle);
        parseOptionalField(stmt->endAngle);
        parseOptionalField(stmt->aspect);
        return stmt;
    }

    inline StmtPtr Parser::ParsePaint() {
        Token start = Advance(); // consume PAINT
        auto stmt = std::make_unique<PaintStmt>();
        stmt->location = start.location;
        stmt->center = ParseCoordinate("PAINT coordinate");
        if (Match(TokenKind::Comma)) {
            stmt->fill = ParseExpr();
        }
        if (Match(TokenKind::Comma)) {
            stmt->border = ParseExpr();
        }
        return stmt;
    }

    inline StmtPtr Parser::ParsePalette() {
        Token start = Advance(); // consume PALETTE
        auto stmt = std::make_unique<PaletteStmt>();
        stmt->location = start.location;
        if (Check(TokenKind::Eof) || Check(TokenKind::Newline) || Check(TokenKind::Colon)) {
            // Bare PALETTE resets the palette to the default colors.
            return stmt;
        }
        if (Match(TokenKind::KwUsing)) {
            stmt->isUsing = true;
            Token arrTok = Peek();
            if (arrTok.kind != TokenKind::Identifier && arrTok.kind != TokenKind::FunctionIdent) {
                sink.Error("expected array name after PALETTE USING", arrTok.location);
                while (!Check(TokenKind::Eof) && !IsStatementEnd(Peek().kind)) {
                    Advance();
                }
                return stmt;
            }
            Advance();
            auto arrVar = std::make_unique<VariableExpr>();
            arrVar->location = arrTok.location;
            arrVar->name = arrTok.text;
            arrVar->tokenKind = arrTok.kind;
            if (Match(TokenKind::LParen)) {
                if (!Check(TokenKind::RParen)) {
                    stmt->usingStart = ParseExpr();
                }
                Expect(TokenKind::RParen, "expected ')' after PALETTE USING array index");
            }
            stmt->usingArray = std::move(arrVar);
            if (Match(TokenKind::Comma)) {
                stmt->usingCount = ParseExpr();
            }
            return stmt;
        }
        stmt->attribute = ParseExpr();
        Expect(TokenKind::Comma, "expected ',' after PALETTE attribute");
        stmt->color = ParseExpr();
        return stmt;
    }

    inline StmtPtr Parser::ParsePset(bool isPreset) {
        Token start = Advance(); // consume PSET / PRESET
        auto stmt = std::make_unique<PsetStmt>();
        stmt->location = start.location;
        stmt->isPreset = isPreset;
        stmt->point = ParseCoordinate(isPreset ? "PRESET coordinate" : "PSET coordinate");
        if (Match(TokenKind::Comma)) {
            stmt->color = ParseExpr();
        }
        return stmt;
    }

    inline StmtPtr Parser::ParseWindow() {
        Token start = Advance(); // consume WINDOW
        auto stmt = std::make_unique<WindowStmt>();
        stmt->location = start.location;
        if (Check(TokenKind::Eof) || Check(TokenKind::Newline) || Check(TokenKind::Colon)) {
            stmt->reset = true;
            return stmt;
        }
        if (Match(TokenKind::KwScreen)) {
            stmt->screen = true;
        }
        if (!Check(TokenKind::LParen)) {
            stmt->reset = true;
            return stmt;
        }
        stmt->start = ParseCoordinate("WINDOW start coordinate");
        Expect(TokenKind::Minus, "expected '-' between WINDOW coordinates");
        stmt->end = ParseCoordinate("WINDOW end coordinate");
        return stmt;
    }

    inline StmtPtr Parser::ParseView() {
        Token start = Advance(); // consume VIEW
        if (Match(TokenKind::KwPrint)) {
            return ParseViewPrint();
        }
        auto stmt = std::make_unique<ViewStmt>();
        stmt->location = start.location;
        if (Check(TokenKind::Eof) || Check(TokenKind::Newline) || Check(TokenKind::Colon)) {
            stmt->reset = true;
            return stmt;
        }
        if (Match(TokenKind::KwScreen)) {
            stmt->screen = true;
        }
        if (!Check(TokenKind::LParen)) {
            stmt->reset = true;
            return stmt;
        }
        stmt->start = ParseCoordinate("VIEW start coordinate");
        Expect(TokenKind::Minus, "expected '-' between VIEW coordinates");
        stmt->end = ParseCoordinate("VIEW end coordinate");
        if (Match(TokenKind::Comma)) {
            if (!Check(TokenKind::Comma) && !IsStatementEnd(Peek().kind) && !Check(TokenKind::Eof)) {
                stmt->fill = ParseExpr();
            }
            if (Match(TokenKind::Comma)) {
                if (!Check(TokenKind::Comma) && !IsStatementEnd(Peek().kind) && !Check(TokenKind::Eof)) {
                    stmt->border = ParseExpr();
                }
            }
        }
        return stmt;
    }

    inline StmtPtr Parser::ParseViewPrint() {
        // VIEW PRINT [topline TO bottomline]
        auto stmt = std::make_unique<ViewPrintStmt>();
        stmt->location = previous.location;
        if (Check(TokenKind::Eof) || Check(TokenKind::Newline) || Check(TokenKind::Colon)) {
            return stmt; // reset
        }
        stmt->topLine = ParseExpr();
        Expect(TokenKind::KwTo, "expected 'TO' in VIEW PRINT range");
        stmt->bottomLine = ParseExpr();
        return stmt;
    }

    inline StmtPtr Parser::ParseOn() {
        Token start = Advance(); // consume ON

        // ON LOCAL ERROR ... — PDS 7.1 compatibility.
        // LOCAL scopes the handler to the current procedure and allows the label to be
        // inside the same SUB/FUNCTION. The handler is automatically restored on procedure exit.
        // Use 2-token lookahead so that ON expr GOTO is not misidentified.
        bool consumedLocal = false;
        if (Check(TokenKind::KwLocal) && Peek2().kind == TokenKind::KwError) {
            Match(TokenKind::KwLocal); // consume LOCAL
            consumedLocal = true;
        }

        // ON ERROR ... (and ON LOCAL ERROR ...)
        if (Match(TokenKind::KwError)) {
            auto stmt = std::make_unique<OnErrorStmt>();
            stmt->location = start.location;
            stmt->isLocal = consumedLocal;

            if (Match(TokenKind::KwGoto)) {
                if (Check(TokenKind::IntegerLiteral) && Peek().text == "0") {
                    Advance();
                    stmt->mode = OnErrorStmt::Mode::Disable;
                    return stmt;
                }

                if (Match(TokenKind::KwLastHandler)) {
                    stmt->mode = OnErrorStmt::Mode::LastHandler;
                    return stmt;
                }

                if (Match(TokenKind::KwNewHandler)) {
                    stmt->mode = OnErrorStmt::Mode::NewHandler;
                    if (Check(TokenKind::IntegerLiteral) || Check(TokenKind::Identifier) || Check(TokenKind::FunctionIdent) || Peek().IsExt()) {
                        Token labelTok = Advance();
                        stmt->label = (labelTok.kind == TokenKind::IntegerLiteral) ? labelTok.text : ParseDottedName(labelTok);
                        return stmt;
                    }
                    sink.Error("expected label or line number after ON ERROR GOTO _NEWHANDLER", Peek().location);
                    return stmt;
                }

                if (Check(TokenKind::IntegerLiteral) || Check(TokenKind::Identifier) || Check(TokenKind::FunctionIdent)) {
                    stmt->mode = OnErrorStmt::Mode::GotoLabel;
                    Token labelTok = Advance();
                    stmt->label = (labelTok.kind == TokenKind::IntegerLiteral) ? labelTok.text : ParseDottedName(labelTok);
                    return stmt;
                }
                sink.Error("expected label or line number after ON ERROR GOTO", Peek().location);
                return stmt;
            }

            if (Match(TokenKind::KwResume)) {
                if (Match(TokenKind::KwNext)) {
                    stmt->mode = OnErrorStmt::Mode::ResumeNext;
                    return stmt;
                }
                sink.Error("expected NEXT after ON ERROR RESUME", Peek().location);
                return stmt;
            }

            sink.Error("expected GOTO or RESUME after ON ERROR", Peek().location);
            return stmt;
        }

        // ON KEY(n) GOSUB ...
        if (Check(TokenKind::KwKey) || Check(TokenKind::KwPen) || Check(TokenKind::KwPlay) ||
            ((Check(TokenKind::Identifier) || Check(TokenKind::KwExtBuiltin)) &&
             (QBX::String::ToUpper(Peek().text) == "STRIG" || QBX::String::ToUpper(Peek().text) == "UEVENT" || QBX::String::ToUpper(Peek().text) == "COM" ||
              QBX::String::ToUpper(Peek().text) == "SIGNAL"))) {
            Token eventTok = Advance();
            auto stmt = std::make_unique<OnEventStmt>();
            stmt->location = start.location;
            const std::string eventUpper = QBX::String::ToUpper(eventTok.text);
            if (eventTok.kind == TokenKind::KwKey) {
                stmt->eventType = OnEventStmt::EventType::Key;
            } else if (eventUpper == Keyword::K_TIMER) {
                stmt->eventType = OnEventStmt::EventType::Timer;
            } else if (eventUpper == Keyword::K_SIGNAL) {
                stmt->eventType = OnEventStmt::EventType::Signal;
            } else if (eventUpper == Keyword::K_UEVENT) {
                stmt->eventType = OnEventStmt::EventType::UEvent;
            } else if (eventTok.kind == TokenKind::KwPen) {
                stmt->eventType = OnEventStmt::EventType::Pen;
            } else if (eventTok.kind == TokenKind::KwPlay) {
                stmt->eventType = OnEventStmt::EventType::Play;
            } else if (eventUpper == Keyword::K_COM) {
                stmt->eventType = OnEventStmt::EventType::Com;
            } else {
                stmt->eventType = OnEventStmt::EventType::Strig;
            }

            if (stmt->eventType == OnEventStmt::EventType::UEvent) {
                if (Match(TokenKind::LParen)) {
                    stmt->n = ParseExpr();
                    Expect(TokenKind::RParen, "expected ')' after user event channel");
                }
            } else {
                if (Match(TokenKind::LParen)) {
                    stmt->n = ParseExpr();
                    Expect(TokenKind::RParen, "expected ')' after event index");
                } else {
                    sink.Error("expected '(' after event name", Peek().location);
                }
            }

            Expect(TokenKind::KwGosub, "expected GOSUB in ON event statement");

            Token labelTok = Peek();
            if (labelTok.kind == TokenKind::IntegerLiteral) {
                stmt->label = Advance().text;
            } else if (IsNameToken(labelTok)) {
                stmt->label = ParseDottedName(Advance());
            } else {
                sink.Error("expected label after GOSUB", labelTok.location);
            }

            return stmt;
        }

        // Parse the selector expression

        ExprPtr selector = ParseExpr();

        if (Match(TokenKind::KwGoto)) {
            // ON expression GOTO label1, label2, ...
            auto stmt = std::make_unique<OnGotoStmt>();
            stmt->location = start.location;
            stmt->selector = std::move(selector);

            // Parse list of target labels (numbers or identifiers)
            do {
                Token targetTok = Peek();
                std::string target;

                if (targetTok.kind == TokenKind::IntegerLiteral) {
                    // Line number: e.g., 100, 200
                    target = Advance().text;
                } else if (IsNameToken(targetTok)) {
                    // Label identifier: e.g., start, loop_end (dotted labels are allowed)
                    target = ParseDottedName(Advance());
                } else {
                    sink.Error("expected label or line number in ON...GOTO", targetTok.location);
                    return nullptr;
                }

                stmt->targets.push_back(target);
            } while (Match(TokenKind::Comma));

            return stmt;
        } else if (Match(TokenKind::KwGosub)) {
            // ON expression GOSUB label1, label2, ...
            auto stmt = std::make_unique<OnGotoStmt>();
            stmt->location = start.location;
            stmt->selector = std::move(selector);
            stmt->isGosub = true;

            do {
                Token targetTok = Peek();
                std::string target;

                if (targetTok.kind == TokenKind::IntegerLiteral) {
                    target = Advance().text;
                } else if (IsNameToken(targetTok)) {
                    target = ParseDottedName(Advance());
                } else {
                    sink.Error("expected label or line number in ON...GOSUB", targetTok.location);
                    return stmt;
                }

                stmt->targets.push_back(target);
            } while (Match(TokenKind::Comma));

            return stmt;
        } else {
            sink.Error("Expected GOTO or GOSUB after ON expression", Peek().location);
            SyncToNextStatement();
            return nullptr;
        }
    }

    inline StmtPtr Parser::ParseGoto() {
        Token start = Advance(); // consume GOTO
        Token targetTok = Peek();
        std::string target;

        if (targetTok.kind == TokenKind::IntegerLiteral || targetTok.kind == TokenKind::FloatLiteral) {
            // Line number: e.g., 100, 200
            target = Advance().text;
        } else if (IsNameToken(targetTok)) {
            // Label identifier: e.g., start, loop_end (dotted labels are allowed)
            target = ParseDottedName(Advance());
        } else {
            sink.Error("expected label name or line number in GOTO", targetTok.location);
            return nullptr;
        }

        auto stmt = std::make_unique<GotoStmt>();
        stmt->location = start.location;
        stmt->label = target;

        return stmt;
    }

    inline StmtPtr Parser::ParseLabel() {
        // This is called when we encounter identifier: at statement level
        // or from other contexts that know a label is coming
        Token labelTok = Peek();

        if (labelTok.kind == TokenKind::IntegerLiteral) {
            // Line number label: 100
            Advance();
            Expect(TokenKind::Colon, "expected ':' after line number label");
        } else if (IsNameToken(labelTok)) {
            // Named label: start: (dotted labels are allowed)
            std::string fullLabel = ParseDottedName(Advance());
            if (!Match(TokenKind::Colon)) {
                sink.Error("expected ':' after label", labelTok.location);
                return nullptr;
            }
            labelTok.text = fullLabel;
        } else {
            sink.Error("expected label name or line number", labelTok.location);
            return nullptr;
        }

        auto stmt = std::make_unique<LabelStmt>();
        stmt->location = labelTok.location;
        stmt->label = labelTok.text;

        return stmt;
    }

    inline StmtPtr Parser::ParseLineNumberStmt() {
        Token lineTok = Advance();

        auto label = std::make_unique<LabelStmt>();
        label->location = lineTok.location;
        label->label = lineTok.text;

        // A line number may be immediately followed by a block terminator (NEXT/LOOP/WEND).
        // In that case the label stands alone and the terminator is left for the enclosing block.
        if (Check(TokenKind::KwNext) || Check(TokenKind::KwLoop) || Check(TokenKind::KwWend) || Check(TokenKind::Colon) || Check(TokenKind::Newline) ||
            Check(TokenKind::Eof)) {
            (void)Match(TokenKind::Colon);
            return label;
        }

        // Line numbers may also precede block terminators that start with END (e.g., "80 END SELECT").
        if (Check(TokenKind::KwEnd)) {
            TokenKind afterEnd = Peek2().kind;
            if (afterEnd == TokenKind::KwSelect || afterEnd == TokenKind::KwSub || afterEnd == TokenKind::KwFunction || afterEnd == TokenKind::KwType ||
                afterEnd == TokenKind::KwDeclare || afterEnd == TokenKind::KwIf || afterEnd == TokenKind::KwExtEnum) {
                return label;
            }
        }

        auto block = std::make_unique<BlockStmt>();
        block->location = lineTok.location;
        block->body.push_back(std::move(label));

        StmtPtr trailing = ParseStatement();
        if (trailing) {
            block->body.push_back(std::move(trailing));
        } else {
            sink.Error("expected statement after line number", lineTok.location);
        }
        return block;
    }

    inline StmtPtr Parser::ParseLock(bool isUnlock) {
        Token start = Advance(); // consume LOCK or UNLOCK
        auto stmt = std::make_unique<LockStmt>();
        stmt->location = start.location;
        stmt->isUnlock = isUnlock;

        Match(TokenKind::Hash); // optional #
        stmt->fileNumber = ParseExpr();

        if (Match(TokenKind::Comma)) {
            if (Match(TokenKind::KwTo)) {
                stmt->endRecord = ParseExpr();
            } else {
                stmt->startRecord = ParseExpr();
                if (Match(TokenKind::KwTo)) {
                    stmt->endRecord = ParseExpr();
                }
            }
        }
        return stmt;
    }

    inline StmtPtr Parser::ParseKey() {
        Token start = Advance(); // consume KEY
        auto stmt = std::make_unique<KeyStmt>();
        stmt->location = start.location;

        // KEY ON | OFF | LIST
        if (Match(TokenKind::KwOn)) {
            stmt->action = KeyStmt::Action::DisplayOn;
            return stmt;
        }
        if (Match(TokenKind::KwOff)) {
            stmt->action = KeyStmt::Action::DisplayOff;
            return stmt;
        }
        if (Check(TokenKind::Identifier)) {
            std::string upper = QBX::String::ToUpper(Peek().text);
            if (upper == "LIST") {
                Advance();
                stmt->action = KeyStmt::Action::List;
                return stmt;
            }
        }

        // KEY(n) ON | OFF | STOP
        if (Match(TokenKind::LParen)) {
            stmt->action = KeyStmt::Action::EventState;
            stmt->n = ParseExpr();
            Expect(TokenKind::RParen, "expected ')' after KEY event number");

            Token stateTok = Peek();
            if (Match(TokenKind::KwOn)) {
                stmt->state = KeyStmt::State::On;
            } else if (Match(TokenKind::KwOff)) {
                stmt->state = KeyStmt::State::Off;
            } else if (Match(TokenKind::KwStop)) {
                stmt->state = KeyStmt::State::Stop;
            } else {
                sink.Error("expected ON, OFF, or STOP after KEY(n)", stateTok.location);
            }
            return stmt;
        }

        // KEY n, stringExpr
        stmt->action = KeyStmt::Action::Set;
        stmt->n = ParseExpr();
        Expect(TokenKind::Comma, "expected ',' after key number in KEY statement");
        stmt->stringExpr = ParseExpr();
        return stmt;
    }

    inline StmtPtr Parser::ParseResume() {
        Token start = Advance(); // consume RESUME
        auto stmt = std::make_unique<ResumeStmt>();
        stmt->location = start.location;

        auto matchKeywordToken = [this](std::string_view word) {
            if (Check(TokenKind::Identifier) || Check(TokenKind::FunctionIdent)) {
                std::string upper = QBX::String::ToUpper(Peek().text);
                if (upper == word) {
                    Advance();
                    return true;
                }
            }
            return false;
        };

        if (Match(TokenKind::KwNext) || matchKeywordToken(KeywordName(TokenKind::KwNext))) {
            stmt->resumeNext = true;
            return stmt;
        }

        if (Check(TokenKind::IntegerLiteral) || Check(TokenKind::FloatLiteral)) {
            stmt->label = Advance().text;
        } else if (IsNameToken(Peek())) {
            stmt->label = ParseDottedName(Advance());
        }

        return stmt;
    }

    inline StmtPtr Parser::ParseError() {
        Token start = Advance(); // consume ERROR
        auto stmt = std::make_unique<ErrorStmt>();
        stmt->location = start.location;

        if (!Check(TokenKind::Eof) && !IsStatementEnd(Peek().kind)) {
            stmt->code = ParseExpr();
        }

        return stmt;
    }

    inline StmtPtr Parser::ParseAssert() {
        Token start = Advance(); // consume _ASSERT
        auto stmt = std::make_unique<AssertStmt>();
        stmt->location = start.location;

        if (Check(TokenKind::Eof) || Check(TokenKind::Newline) || Check(TokenKind::Colon)) {
            sink.Error("expected condition after _ASSERT", start.location);
            return stmt;
        }

        stmt->condition = ParseExpr();

        if (Match(TokenKind::Comma)) {
            if (Check(TokenKind::Eof) || Check(TokenKind::Newline) || Check(TokenKind::Colon)) {
                sink.Error("expected error message after ',' in _ASSERT", Peek().location);
                return stmt;
            }
            stmt->message = ParseExpr();
        }

        return stmt;
    }

    inline StmtPtr Parser::ParseCommon() {
        Token start = Advance();
        auto stmt = std::make_unique<CommonStmt>();
        stmt->location = start.location;

        bool isShared = Match(TokenKind::KwShared);

        if (Match(TokenKind::Slash)) {
            if (Check(TokenKind::Identifier)) {
                stmt->blockName = Advance().text;
            } else {
                sink.Error("Expected block name in COMMON", Peek().location);
            }
            if (!Match(TokenKind::Slash)) {
                sink.Error("Expected '/' after block name in COMMON", Peek().location);
            }
        } else {
            stmt->blockName = "_BLANK";
        }

        bool stmtExtDynamic = false;
        bool stmtExtStatic = false;
        while (true) {
            if (Match(TokenKind::KwExtDynamic)) {
                stmtExtDynamic = true;
                continue;
            }
            if (Match(TokenKind::KwExtStatic)) {
                stmtExtStatic = true;
                continue;
            }
            break;
        }

        std::optional<TypeRef> sharedType;
        if (Match(TokenKind::KwAs)) {
            sharedType = ParseTypeRef();
        }

        do {
            if (Check(TokenKind::Eof) || Check(TokenKind::Newline) || Check(TokenKind::Colon))
                break;
            DimDecl decl = ParseOneDimDecl(false);
            if (decl.name.empty()) {
                break;
            }
            if (decl.initializer.has_value()) {
                decl.initializer.reset();
            }
            if (decl.type.kind == TypeRef::Kind::Unknown && sharedType.has_value()) {
                decl.type = sharedType.value();
            }
            if (!decl.forceDynamicArray && !decl.forceFixedArray) {
                if (stmtExtDynamic) {
                    decl.forceDynamicArray = true;
                }
                if (stmtExtStatic) {
                    decl.forceFixedArray = true;
                }
            }
            decl.isShared = isShared;
            stmt->vars.push_back(std::move(decl));
        } while (Match(TokenKind::Comma));
        return stmt;
    }

    inline StmtPtr Parser::ParseShared() {
        Token start = Advance(); // consume SHARED
        auto stmt = std::make_unique<SharedStmt>();
        stmt->location = start.location;

        bool stmtExtDynamic = false;
        bool stmtExtStatic = false;
        while (true) {
            if (Match(TokenKind::KwExtDynamic)) {
                stmtExtDynamic = true;
                continue;
            }
            if (Match(TokenKind::KwExtStatic)) {
                stmtExtStatic = true;
                continue;
            }
            break;
        }

        std::optional<TypeRef> sharedType;
        if (Match(TokenKind::KwAs)) {
            sharedType = ParseTypeRef();
        }

        // SHARED [AS type] var1 [()][AS type], var2 ...
        // Inside SUB/FUNCTION this makes module-level variables visible.
        do {
            DimDecl decl = ParseOneDimDecl(false);
            if (decl.name.empty()) {
                sink.Error("expected variable name in SHARED", Peek().location);
                break;
            }
            // SHARED does not allow initializer syntax; discard one if the parser picked it up.
            if (decl.initializer.has_value()) {
                decl.initializer.reset();
            }
            if (decl.type.kind == TypeRef::Kind::Unknown && sharedType.has_value()) {
                decl.type = sharedType.value();
            }
            if (!decl.forceDynamicArray && !decl.forceFixedArray) {
                if (stmtExtDynamic) {
                    decl.forceDynamicArray = true;
                }
                if (stmtExtStatic) {
                    decl.forceFixedArray = true;
                }
            }
            decl.isShared = true;
            stmt->vars.push_back(std::move(decl));
        } while (Match(TokenKind::Comma));

        return stmt;
    }

    inline StmtPtr Parser::ParseData() {
        Token start = Advance();
        auto stmt = std::make_unique<DataStmt>();
        stmt->location = start.location;

        // DATA items are raw source slices: numbers, unquoted strings, or quoted strings.
        // The flat data buffer is emitted later with an offset table, so surrounding
        // whitespace and comma separators are not stored. Spaces inside quoted strings
        // and within unquoted strings are preserved exactly as QB64-PE does.
        auto isDataEnd = [](TokenKind kind) { return kind == TokenKind::Newline || kind == TokenKind::Colon || kind == TokenKind::Eof; };

        // A bare DATA statement (with no arguments) produces one empty item in QBasic / QB64-PE.
        if (Check(TokenKind::Eof) || isDataEnd(Peek().kind)) {
            stmt->items.emplace_back("");
            return stmt;
        }

        while (true) {
            std::size_t itemStart = Peek().location.offset;
            std::size_t itemEnd = itemStart;
            while (!Check(TokenKind::Eof) && !isDataEnd(Peek().kind) && !Check(TokenKind::Comma)) {
                Token t = Advance();
                itemEnd = t.location.offset + t.location.length;
            }
            stmt->items.emplace_back(lexer.SourceSlice(itemStart, itemEnd - itemStart));
            if (!Match(TokenKind::Comma)) {
                break;
            }
        }
        return stmt;
    }

    inline StmtPtr Parser::ParseLSet(bool isRset) {
        Token start = Advance(); // consume LSET / RSET
        auto stmt = std::make_unique<LSetStmt>();
        stmt->location = start.location;
        stmt->isRset = isRset;

        stmt->target = ParsePrimary();

        Expect(TokenKind::Eq, "expected '=' in LSET/RSET");
        stmt->value = ParseExpr();

        return stmt;
    }

    inline StmtPtr Parser::ParseMidStmt() {
        Token start = Advance(); // consume KwMid
        auto stmt = std::make_unique<MidStmt>();
        stmt->location = start.location;

        Expect(TokenKind::LParen, "expected '(' after MID$");
        stmt->target = ParseExpr();
        Expect(TokenKind::Comma, "expected ',' after string variable in MID$ statement");
        stmt->start = ParseExpr();
        if (Match(TokenKind::Comma)) {
            stmt->length = ParseExpr();
        }
        Expect(TokenKind::RParen, "expected ')' after arguments in MID$ statement");
        Expect(TokenKind::Eq, "expected '=' in MID$ statement");
        stmt->value = ParseExpr();
        return stmt;
    }

    inline StmtPtr Parser::ParseAscStmt(SourceLocation loc) {
        Expect(TokenKind::LParen, "expected '(' after ASC");
        auto stmt = std::make_unique<AscStmt>();
        stmt->location = loc;
        stmt->target = ParseExpr();
        if (Match(TokenKind::Comma)) {
            stmt->position = ParseExpr();
        }
        Expect(TokenKind::RParen, "expected ')' after arguments in ASC statement");
        Expect(TokenKind::Eq, "expected '=' in ASC statement");
        stmt->value = ParseExpr();
        return stmt;
    }

    inline StmtPtr Parser::ParseField() {
        Token start = Advance(); // consume FIELD
        auto stmt = std::make_unique<FieldStmt>();
        stmt->location = start.location;

        Match(TokenKind::Hash);
        stmt->fileNum = ParseExpr();
        Expect(TokenKind::Comma, "expected ',' after file number in FIELD");

        do {
            FieldStmt::FieldItem item;
            item.width = ParseExpr();
            Expect(TokenKind::KwAs, "expected AS in FIELD");

            Token varTok = Peek();
            if (IsNameToken(varTok)) {
                item.varName = ParseDottedName(Advance());
            } else {
                sink.Error("expected string variable name in FIELD", Peek().location);
            }
            stmt->fields.push_back(std::move(item));
        } while (Match(TokenKind::Comma));

        return stmt;
    }

    inline StmtPtr Parser::ParseRead() {
        Token start = Advance();
        auto stmt = std::make_unique<ReadStmt>();
        stmt->location = start.location;

        while (!Check(TokenKind::Eof) && !IsStatementEnd(Peek().kind)) {
            stmt->targets.push_back(ParseExpr());
            if (!Match(TokenKind::Comma)) {
                break;
            }
        }
        return stmt;
    }

    inline StmtPtr Parser::ParseRestore() {
        Token start = Advance();
        auto stmt = std::make_unique<RestoreStmt>();
        stmt->location = start.location;

        if (!Check(TokenKind::Eof) && !IsStatementEnd(Peek().kind)) {
            // RESTORE can take a label or line number
            Token t = Peek();
            if (t.kind == TokenKind::IntegerLiteral || t.kind == TokenKind::FloatLiteral) {
                stmt->label = Advance().text;
            } else if (IsNameToken(t)) {
                stmt->label = ParseDottedName(Advance());
            } else {
                // Skip invalid token to recover
                Advance();
            }
        }
        return stmt;
    }

    inline StmtPtr Parser::ParseErase() {
        Token start = Advance();
        auto stmt = std::make_unique<EraseStmt>();
        stmt->location = start.location;

        do {
            Token nameTok = Peek();
            if (nameTok.kind != TokenKind::Identifier && nameTok.kind != TokenKind::FunctionIdent && nameTok.kind != TokenKind::KwExtBuiltin) {
                sink.Error("expected array name in ERASE", nameTok.location);
                break;
            }
            EraseStmt::Item item;
            item.name = Advance().text;

            // Build an expression chain: name(idx1).member1(idx2).member2 ...
            // Start with a VariableExpr for the base name.
            ExprPtr chain;
            {
                auto v = std::make_unique<VariableExpr>();
                v->location = nameTok.location;
                v->name = item.name;
                v->tokenKind = nameTok.kind;
                v->builtinId = nameTok.builtinId;
                chain = std::move(v);
            }

            // Handle optional subscript for the base: a(idx)
            if (Match(TokenKind::LParen)) {
                auto idx = std::make_unique<IndexExpr>();
                idx->location = nameTok.location;
                idx->name = item.name;
                idx->indices.push_back(ParseExpr());
                while (Match(TokenKind::Comma)) {
                    idx->indices.push_back(ParseExpr());
                }
                Expect(TokenKind::RParen, "expected ')' in ERASE subscript");
                chain = std::move(idx);
            }

            // Handle chain of .member(idx)... following, building nested expressions.
            // When we reach a .memberLeaf with no further '.' after it, that is the target array.
            bool inChain = false;
            while (Check(TokenKind::Dot)) {
                Advance(); // consume '.'
                Token memberTok = Peek();
                if (memberTok.kind != TokenKind::Identifier && memberTok.kind != TokenKind::FunctionIdent) {
                    break; // unexpected, stop
                }
                std::string memberName = Advance().text;

                // Check for subscript after member name.
                if (Match(TokenKind::LParen)) {
                    auto idx2 = ParseExpr();
                    std::vector<ExprPtr> moreIndices;
                    while (Match(TokenKind::Comma)) {
                        moreIndices.push_back(ParseExpr());
                    }
                    Expect(TokenKind::RParen, "expected ')' in ERASE member subscript");

                    if (Check(TokenKind::Dot)) {
                        // Chain continues: build IndexExpr(MemberExpr(chain, memberName), [idx2, ...])
                        auto memExpr = std::make_unique<MemberExpr>();
                        memExpr->object = std::move(chain);
                        memExpr->member = memberName;
                        auto idxExpr = std::make_unique<IndexExpr>();
                        idxExpr->object = std::move(memExpr);
                        idxExpr->indices.push_back(std::move(idx2));
                        for (auto &mi : moreIndices) {
                            idxExpr->indices.push_back(std::move(mi));
                        }
                        chain = std::move(idxExpr);
                        inChain = true;
                    } else {
                        // ERASE member array does not accept element subscripts.
                        sink.Error("ERASE member array does not accept element subscripts", memberTok.location);
                        item.memberObject = std::move(chain);
                        item.member = memberName;
                        inChain = true;
                        break;
                    }
                } else {
                    // No subscript: this memberName is the leaf array to erase.
                    item.memberObject = std::move(chain);
                    item.member = memberName;
                    inChain = true;
                    break;
                }
            }

            if (!inChain) {
                // Simple case: ERASE arr or ERASE arr(idx) — no member access.
                // Keep legacy item.name (already set) and item.index (not set here).
                // The chain is either VariableExpr or IndexExpr; for backward compat,
                // don't set memberObject when there's no member involved.
            }

            stmt->arrays.push_back(std::move(item));
        } while (Match(TokenKind::Comma));

        return stmt;
    }

    inline StmtPtr Parser::ParseSwap() {
        Token start = Advance();
        auto stmt = std::make_unique<SwapStmt>();
        stmt->location = start.location;

        stmt->a = ParseExpr();
        if (!Match(TokenKind::Comma)) {
            sink.Error("expected ',' in SWAP statement", Peek().location);
            return stmt;
        }
        stmt->b = ParseExpr();
        return stmt;
    }

    inline StmtPtr Parser::ParseExit() {
        Token start = Advance();
        auto stmt = std::make_unique<ExitStmt>();
        stmt->location = start.location;

        if (Match(TokenKind::KwSub)) {
            stmt->target = ExitStmt::Target::Sub;
        } else if (Match(TokenKind::KwFunction)) {
            stmt->target = ExitStmt::Target::Function;
        } else if (Match(TokenKind::KwDef)) {
            stmt->target = ExitStmt::Target::DefFn;
        } else if (Match(TokenKind::KwFor)) {
            stmt->target = ExitStmt::Target::For;
        } else if (Match(TokenKind::KwDo)) {
            stmt->target = ExitStmt::Target::Do;
        } else if (Match(TokenKind::KwWhile)) {
            stmt->target = ExitStmt::Target::While;
        } else if (Match(TokenKind::KwSelect)) {
            stmt->target = ExitStmt::Target::Select;
        } else if (Match(TokenKind::KwCase)) {
            stmt->target = ExitStmt::Target::Case;
        } else {
            sink.Error("expected EXIT target (SUB/FUNCTION/FOR/DO/WHILE/SELECT/CASE)", Peek().location);
        }

        return stmt;
    }

    inline StmtPtr Parser::ParseGetPut(bool isGet) {
        Token start = Advance();
        auto stmt = std::make_unique<GetPutStmt>();
        stmt->location = start.location;
        stmt->isGet = isGet;

        // Graphics buffer form: GET (x1,y1)-(x2,y2), array
        //                       PUT (x,y), array [, [_CLIP] [PSET|PRESET|XOR|OR|AND]] [, border]
        if (Check(TokenKind::LParen) || Check(TokenKind::KwStep)) {
            stmt->isGraphics = true;
            stmt->start = ParseCoordinate(isGet ? "GET start" : "PUT coordinate");

            if (isGet) {
                if (!Match(TokenKind::Minus)) {
                    sink.Error("expected '-' between GET coordinates", Peek().location);
                    return stmt;
                }
                stmt->end = ParseCoordinate("GET end");
            }

            if (!Match(TokenKind::Comma)) {
                sink.Error("expected ',' after GET/PUT coordinates", Peek().location);
                return stmt;
            }

            stmt->array = ParseExpr();

            if (!isGet && Match(TokenKind::Comma)) {
                if (!Check(TokenKind::Eof) && !IsStatementEnd(Peek().kind)) {
                    if (Match(TokenKind::KwClip)) {
                        stmt->clip = true;
                    }

                    if (!Check(TokenKind::Eof) && !IsStatementEnd(Peek().kind) && !Check(TokenKind::Comma)) {
                        Token actionTok = Advance();
                        stmt->action = actionTok.text;
                    }
                }

                if (Match(TokenKind::Comma)) {
                    if (!Check(TokenKind::Eof) && !IsStatementEnd(Peek().kind)) {
                        stmt->border = ParseExpr();
                    }
                }
            }
            return stmt;
        }

        // File I/O form: GET/PUT [#]filenum [, recnum], variable
        Match(TokenKind::Hash);
        if (Check(TokenKind::Newline) || Check(TokenKind::Colon) || Check(TokenKind::Eof)) {
            sink.Error("expected file number in GET/PUT", Peek().location);
            return stmt;
        }
        stmt->fileNum = ParseExpr();

        if (Match(TokenKind::Comma)) {
            if (!Check(TokenKind::Comma) && !IsStatementEnd(Peek().kind) && !Check(TokenKind::Eof)) {
                stmt->recNum = ParseExpr();
            }
            if (!IsStatementEnd(Peek().kind) && !Check(TokenKind::Eof)) {
                if (!Match(TokenKind::Comma)) {
                    sink.Error("expected ',' before GET/PUT target", Peek().location);
                }
            }
        }

        if (!IsStatementEnd(Peek().kind) && !Check(TokenKind::Eof)) {
            stmt->variable = ParseExpr();
        }

        return stmt;
    }

    inline StmtPtr Parser::ParseCall() {
        Token start = Advance();
        auto stmt = std::make_unique<CallStmt>();
        stmt->location = start.location;
        stmt->isExplicitCall = true;
        stmt->isCalls = (start.kind == TokenKind::KwCalls);
        const std::string kwName = stmt->isCalls ? "CALLS" : "CALL";

        if (IsNameToken(Peek())) {
            Token target = Advance();
            stmt->name = ParseDottedName(target);
            stmt->kind = target.kind;
            stmt->builtinId = target.builtinId;
        } else {
            sink.Error("expected " + kwName + " target", Peek().location);
            return stmt;
        }
        if (Check(TokenKind::LParen)) {
            Advance(); // consume '('
            if (!Check(TokenKind::RParen)) {
                do {
                    stmt->args.push_back(ParseExpr());
                } while (Match(TokenKind::Comma));
            } else {
                sink.Error(kwName + " with parentheses requires at least one argument; use " + kwName + " name for no-argument procedures", Peek().location);
            }
            Expect(TokenKind::RParen, "expected ')' after " + kwName + " args");
        } else if (!IsStatementSeparator(Peek().kind) && !Check(TokenKind::Eof)) {
            sink.Error(kwName + " requires arguments to be enclosed in parentheses", Peek().location);
        }
        return stmt;
    }

    inline StmtPtr Parser::ParseTimer() {
        Token start = Advance(); // consume TIMER
        auto stmt = std::make_unique<TimerStmt>();
        stmt->location = start.location;

        if (Match(TokenKind::LParen)) {
            stmt->id = ParseExpr();
            Expect(TokenKind::RParen, "expected ')' after timer id");
        }

        if (Match(TokenKind::KwOn)) {
            stmt->mode = TimerStmt::Mode::On;
        } else if (Match(TokenKind::KwOff)) {
            stmt->mode = TimerStmt::Mode::Off;
        } else if (Match(TokenKind::KwStop)) {
            stmt->mode = TimerStmt::Mode::Stop;
        } else if (Peek().kind == TokenKind::KwExtBuiltin && QBX::String::ToUpper(Peek().text) == Keyword::K_FREE) {
            Advance();
            stmt->mode = TimerStmt::Mode::Free;
        } else {
            sink.Error("expected ON, OFF, STOP, or FREE after TIMER", Peek().location);
        }
        return stmt;
    }

    inline StmtPtr Parser::ParseDepthBuffer() {
        Token start = Advance(); // consume _DEPTHBUFFER
        auto stmt = std::make_unique<DepthBufferStmt>();
        stmt->location = start.location;

        if (Match(TokenKind::KwOn)) {
            stmt->mode = DepthBufferStmt::Mode::On;
        } else if (Match(TokenKind::KwOff)) {
            stmt->mode = DepthBufferStmt::Mode::Off;
        } else if (Match(TokenKind::KwLock)) {
            stmt->mode = DepthBufferStmt::Mode::Lock;
        } else if (Peek().kind == TokenKind::KwExtBuiltin && QBX::String::ToUpper(Peek().text) == Keyword::K__CLEAR) {
            Advance();
            stmt->mode = DepthBufferStmt::Mode::Clear;
        } else {
            sink.Error("expected ON, OFF, LOCK, or _CLEAR after _DEPTHBUFFER", Peek().location);
        }

        if (Match(TokenKind::Comma)) {
            if (Check(TokenKind::Eof) || Check(TokenKind::Newline) || Check(TokenKind::Colon)) {
                sink.Error("expected image handle after ',' in _DEPTHBUFFER", Peek().location);
            } else {
                stmt->handle = ParseExpr();
            }
        }

        return stmt;
    }

    inline StmtPtr Parser::ParseSignal() {
        Token start = Advance(); // consume SIGNAL

        // 1. SIGNAL ON / OFF / STOP (without signal number)
        if (Match(TokenKind::KwOn)) {
            auto stmt = std::make_unique<SignalStmt>();
            stmt->location = start.location;
            stmt->mode = SignalStmt::Mode::On;
            return stmt;
        }
        if (Match(TokenKind::KwOff)) {
            auto stmt = std::make_unique<SignalStmt>();
            stmt->location = start.location;
            stmt->mode = SignalStmt::Mode::Off;
            return stmt;
        }
        if (Match(TokenKind::KwStop)) {
            auto stmt = std::make_unique<SignalStmt>();
            stmt->location = start.location;
            stmt->mode = SignalStmt::Mode::Stop;
            return stmt;
        }

        // 2. Parenthesized form: SIGNAL(sig) [ON | OFF | STOP] or SIGNAL(sig [, pid])
        if (Match(TokenKind::LParen)) {
            ExprPtr first = ParseExpr();
            ExprPtr second = nullptr;
            if (Match(TokenKind::Comma)) {
                second = ParseExpr();
            }
            Expect(TokenKind::RParen, "expected ')' after SIGNAL argument(s)");

            if (Match(TokenKind::KwOn)) {
                if (second) {
                    sink.Error("SIGNAL ON does not take a process ID", start.location);
                }
                auto stmt = std::make_unique<SignalStmt>();
                stmt->location = start.location;
                stmt->sig = std::move(first);
                stmt->mode = SignalStmt::Mode::On;
                return stmt;
            }
            if (Match(TokenKind::KwOff)) {
                if (second) {
                    sink.Error("SIGNAL OFF does not take a process ID", start.location);
                }
                auto stmt = std::make_unique<SignalStmt>();
                stmt->location = start.location;
                stmt->sig = std::move(first);
                stmt->mode = SignalStmt::Mode::Off;
                return stmt;
            }
            if (Match(TokenKind::KwStop)) {
                if (second) {
                    sink.Error("SIGNAL STOP does not take a process ID", start.location);
                }
                auto stmt = std::make_unique<SignalStmt>();
                stmt->location = start.location;
                stmt->sig = std::move(first);
                stmt->mode = SignalStmt::Mode::Stop;
                return stmt;
            }

            sink.Error("SIGNAL statement with argument list in parentheses requires CALL; use 'CALL SIGNAL(...)' or 'SIGNAL sig [, pid]'", start.location);
            return nullptr;
        }

        // 3. Unparenthesized: SIGNAL sig [ON | OFF | STOP] or SIGNAL sig [, pid]
        if (Check(TokenKind::Newline) || Check(TokenKind::Colon) || Check(TokenKind::Eof)) {
            sink.Error("expected ON, OFF, STOP, or signal number after SIGNAL", start.location);
            return nullptr;
        }

        ExprPtr first = ParseExpr();
        if (Match(TokenKind::KwOn)) {
            auto stmt = std::make_unique<SignalStmt>();
            stmt->location = start.location;
            stmt->sig = std::move(first);
            stmt->mode = SignalStmt::Mode::On;
            return stmt;
        }
        if (Match(TokenKind::KwOff)) {
            auto stmt = std::make_unique<SignalStmt>();
            stmt->location = start.location;
            stmt->sig = std::move(first);
            stmt->mode = SignalStmt::Mode::Off;
            return stmt;
        }
        if (Match(TokenKind::KwStop)) {
            auto stmt = std::make_unique<SignalStmt>();
            stmt->location = start.location;
            stmt->sig = std::move(first);
            stmt->mode = SignalStmt::Mode::Stop;
            return stmt;
        }

        auto stmt = std::make_unique<RaiseSignalStmt>();
        stmt->location = start.location;
        stmt->sig = std::move(first);
        if (Match(TokenKind::Comma)) {
            stmt->pid = ParseExpr();
        }
        return stmt;
    }

    inline StmtPtr Parser::ParseUEvent() {
        Token start = Advance(); // consume UEVENT

        // 1. UEVENT ON / OFF / STOP (without channel number)
        if (Match(TokenKind::KwOn)) {
            auto stmt = std::make_unique<UEventStmt>();
            stmt->location = start.location;
            stmt->mode = UEventStmt::Mode::On;
            return stmt;
        }
        if (Match(TokenKind::KwOff)) {
            auto stmt = std::make_unique<UEventStmt>();
            stmt->location = start.location;
            stmt->mode = UEventStmt::Mode::Off;
            return stmt;
        }
        if (Match(TokenKind::KwStop)) {
            auto stmt = std::make_unique<UEventStmt>();
            stmt->location = start.location;
            stmt->mode = UEventStmt::Mode::Stop;
            return stmt;
        }

        // 2. Either UEVENT(channel) [ON | OFF | STOP]
        // or UEVENT channel [ON | OFF | STOP]
        bool hasParen = Match(TokenKind::LParen);
        ExprPtr channel = ParseExpr();
        if (hasParen) {
            Expect(TokenKind::RParen, "expected ')' after user event channel");
        }

        if (Match(TokenKind::KwOn)) {
            auto stmt = std::make_unique<UEventStmt>();
            stmt->location = start.location;
            stmt->channel = std::move(channel);
            stmt->mode = UEventStmt::Mode::On;
            return stmt;
        }
        if (Match(TokenKind::KwOff)) {
            auto stmt = std::make_unique<UEventStmt>();
            stmt->location = start.location;
            stmt->channel = std::move(channel);
            stmt->mode = UEventStmt::Mode::Off;
            return stmt;
        }
        if (Match(TokenKind::KwStop)) {
            auto stmt = std::make_unique<UEventStmt>();
            stmt->location = start.location;
            stmt->channel = std::move(channel);
            stmt->mode = UEventStmt::Mode::Stop;
            return stmt;
        }

        sink.Error("expected ON, OFF, or STOP after UEVENT", start.location);
        return nullptr;
    }

    inline StmtPtr Parser::ParseSetUEvent() {
        Token start = Advance(); // consume SETUEVENT

        // Reject bare parenthesized invocation: SETUEVENT(...) without CALL
        if (Check(TokenKind::LParen)) {
            sink.Error("SETUEVENT statement with argument list in parentheses requires CALL; use 'CALL SETUEVENT(...)' or 'SETUEVENT [channel]'",
                       start.location);
            return nullptr;
        }

        auto stmt = std::make_unique<SetUEventStmt>();
        stmt->location = start.location;

        if (!Check(TokenKind::Eof) && !IsStatementEnd(Peek().kind) && !Check(TokenKind::KwElse)) {
            stmt->channel = ParseExpr();
        }

        return stmt;
    }

    inline StmtPtr Parser::ParseSystemLike() {
        Token start = Advance();
        if (start.kind == TokenKind::KwSystem) {
            auto stmt = std::make_unique<SystemStmt>();
            stmt->location = start.location;
            if (!Check(TokenKind::Eof) && !IsStatementEnd(Peek().kind) && !Check(TokenKind::KwElse)) {
                stmt->exitCode = ParseExpr();
            }
            return stmt;
        }

        auto stmt = std::make_unique<EndStmt>();
        stmt->location = start.location;
        if (!Check(TokenKind::Eof) && !IsStatementEnd(Peek().kind) && !Check(TokenKind::KwElse)) {
            stmt->exitCode = ParseExpr();
        }
        return stmt;
    }

    inline StmtPtr Parser::ParseAssignOrCall() {
        if (Check(TokenKind::KwMid) || Peek().builtinId == BuiltinId::Mid) {
            return ParseMidStmt();
        }
        if (!IsNameToken(Peek())) {
            sink.Error("expected statement", Peek().location);
            return nullptr;
        }

        Token id = Advance();
        if (id.builtinId == BuiltinId::Asc && Check(TokenKind::LParen)) {
            return ParseAscStmt(id.location);
        }

        auto isExprStart = [](TokenKind kind) {
            if (kind == TokenKind::IntegerLiteral || kind == TokenKind::FloatLiteral || kind == TokenKind::StringLiteral || kind == TokenKind::Identifier ||
                kind == TokenKind::FunctionIdent || kind == TokenKind::LParen || kind == TokenKind::Plus || kind == TokenKind::Minus ||
                kind == TokenKind::KwNot) {
                return true;
            }
            return kind >= TokenKind::KwExtAndAlso && kind <= TokenKind::KwExtReserved;
        };

        bool isAtLineStart = (previous.kind == TokenKind::Newline || previous.kind == TokenKind::Eof);

        switch (id.builtinId) {
        case BuiltinId::SetAlpha: {
            auto stmt = std::make_unique<CallStmt>();
            stmt->location = id.location;
            stmt->name = id.text;
            stmt->kind = id.kind;
            stmt->builtinId = id.builtinId;

            // alpha
            stmt->args.push_back(ParseExpr());

            ExprPtr color1;
            ExprPtr color2;
            ExprPtr handle;

            if (Match(TokenKind::Comma)) {
                if (!Check(TokenKind::Comma) && !IsStatementEnd(Peek().kind) && !Check(TokenKind::Eof)) {
                    color1 = ParseExpr();
                    if (Match(TokenKind::KwTo)) {
                        color2 = ParseExpr();
                    }
                }
                if (Match(TokenKind::Comma)) {
                    if (!IsStatementEnd(Peek().kind) && !Check(TokenKind::Eof)) {
                        handle = ParseExpr();
                    }
                }
            }

            stmt->args.push_back(std::move(color1));
            stmt->args.push_back(std::move(color2));
            stmt->args.push_back(std::move(handle));

            return stmt;
        }
        case BuiltinId::AcceptFileDrop: {
            auto stmt = std::make_unique<CallStmt>();
            stmt->location = id.location;
            stmt->name = id.text;
            stmt->kind = id.kind;
            stmt->builtinId = id.builtinId;
            if (Check(TokenKind::KwOn)) {
                Advance();
            } else if (Check(TokenKind::KwOff)) {
                Advance();
                auto lit = std::make_unique<IntLiteralExpr>();
                lit->location = id.location;
                lit->value = 0;
                stmt->args.push_back(std::move(lit));
                return stmt;
            } else if (isExprStart(Peek().kind)) {
                stmt->args.push_back(ParseExpr());
                return stmt;
            }
            auto lit = std::make_unique<IntLiteralExpr>();
            lit->location = id.location;
            lit->value = 1;
            stmt->args.push_back(std::move(lit));
            return stmt;
        }
        case BuiltinId::Resize: {
            auto stmt = std::make_unique<CallStmt>();
            stmt->location = id.location;
            stmt->name = id.text;
            stmt->kind = id.kind;
            stmt->builtinId = id.builtinId;
            int64_t mode = 0;
            if (Check(TokenKind::KwOn)) {
                Advance();
                mode = 1;
            } else if (Check(TokenKind::KwOff)) {
                Advance();
                mode = 0;
            } else if (Peek().kind == TokenKind::KwExtBuiltin && QBX::String::ToUpper(Peek().text) == Keyword::K__STRETCH) {
                Advance();
                mode = 2;
            } else if (Peek().kind == TokenKind::KwExtBuiltin && QBX::String::ToUpper(Peek().text) == Keyword::K__SMOOTH) {
                Advance();
                mode = 3;
            } else {
                sink.Error("expected ON, OFF, _STRETCH, or _SMOOTH after _RESIZE", id.location);
            }
            auto lit = std::make_unique<IntLiteralExpr>();
            lit->location = id.location;
            lit->value = mode;
            stmt->args.push_back(std::move(lit));
            return stmt;
        }
        case BuiltinId::Blink: {
            auto stmt = std::make_unique<CallStmt>();
            stmt->location = id.location;
            stmt->name = id.text;
            stmt->kind = id.kind;
            stmt->builtinId = id.builtinId;
            if (Check(TokenKind::KwOn)) {
                Advance();
            } else if (Check(TokenKind::KwOff)) {
                Advance();
                auto lit = std::make_unique<IntLiteralExpr>();
                lit->location = id.location;
                lit->value = 0;
                stmt->args.push_back(std::move(lit));
                return stmt;
            } else if (isExprStart(Peek().kind)) {
                stmt->args.push_back(ParseExpr());
                return stmt;
            }
            auto lit = std::make_unique<IntLiteralExpr>();
            lit->location = id.location;
            lit->value = 1;
            stmt->args.push_back(std::move(lit));
            return stmt;
        }
        case BuiltinId::Console: {
            auto stmt = std::make_unique<CallStmt>();
            stmt->location = id.location;
            stmt->name = id.text;
            stmt->kind = id.kind;
            stmt->builtinId = id.builtinId;
            if (Check(TokenKind::KwOn)) {
                Advance();
            } else if (Check(TokenKind::KwOff)) {
                Advance();
                auto lit = std::make_unique<IntLiteralExpr>();
                lit->location = id.location;
                lit->value = 0;
                stmt->args.push_back(std::move(lit));
                return stmt;
            } else if (isExprStart(Peek().kind)) {
                stmt->args.push_back(ParseExpr());
                return stmt;
            }
            auto lit = std::make_unique<IntLiteralExpr>();
            lit->location = id.location;
            lit->value = 1;
            stmt->args.push_back(std::move(lit));
            return stmt;
        }
        case BuiltinId::ConsoleCursor: {
            auto stmt = std::make_unique<CallStmt>();
            stmt->location = id.location;
            stmt->name = id.text;
            stmt->kind = id.kind;
            stmt->builtinId = id.builtinId;

            auto addIntLiteral = [&](int64_t value) {
                auto lit = std::make_unique<IntLiteralExpr>();
                lit->location = id.location;
                lit->value = value;
                stmt->args.push_back(std::move(lit));
            };

            if (Check(TokenKind::KwHide)) {
                Advance();
                addIntLiteral(0);
            } else if (Check(TokenKind::KwShow)) {
                Advance();
                addIntLiteral(1);
            }

            if (Match(TokenKind::Comma)) {
                if (stmt->args.empty()) {
                    addIntLiteral(-1);
                }
                if (!Check(TokenKind::Eof) && !IsStatementEnd(Peek().kind) && isExprStart(Peek().kind)) {
                    stmt->args.push_back(ParseExpr());
                } else {
                    addIntLiteral(-1);
                }
            } else if (stmt->args.empty()) {
                addIntLiteral(-1);
                addIntLiteral(-1);
            } else {
                addIntLiteral(-1);
            }
            return stmt;
        }
        case BuiltinId::ConsoleFont: {
            auto stmt = std::make_unique<CallStmt>();
            stmt->location = id.location;
            stmt->name = id.text;
            stmt->kind = id.kind;
            stmt->builtinId = id.builtinId;
            stmt->args.push_back(ParseExpr());
            Expect(TokenKind::Comma, "expected ',' after font name in _CONSOLEFONT");
            stmt->args.push_back(ParseExpr());
            return stmt;
        }
        case BuiltinId::ConsoleTitle: {
            auto stmt = std::make_unique<CallStmt>();
            stmt->location = id.location;
            stmt->name = id.text;
            stmt->kind = id.kind;
            stmt->builtinId = id.builtinId;
            stmt->args.push_back(ParseExpr());
            return stmt;
        }
        case BuiltinId::Continue: {
            auto stmt = std::make_unique<ContinueStmt>();
            stmt->location = id.location;
            return stmt;
        }
        case BuiltinId::AllowFullscreen: {
            auto stmt = std::make_unique<CallStmt>();
            stmt->location = id.location;
            stmt->name = id.text;
            stmt->kind = id.kind;
            stmt->builtinId = id.builtinId;

            int64_t mode = 3;   // 0 = OFF, 1 = STRETCH, 2 = SQUAREPIXELS, 3 = ALL (default)
            int64_t smooth = 2; // 0 = OFF, 1 = SMOOTH, 2 = ALL (default)

            auto makeFlagLit = [&](int64_t val, const SourceLocation &loc) {
                auto lit = std::make_unique<IntLiteralExpr>();
                lit->location = loc;
                lit->value = val;
                lit->numericValue = static_cast<long double>(val);
                lit->rawText = std::to_string(val);
                return lit;
            };

            if (!Check(TokenKind::Eof) && !IsStatementEnd(Peek().kind)) {
                if (!Check(TokenKind::Comma)) {
                    Token tok = Advance();
                    std::string upper = QBX::String::ToUpper(tok.text);
                    if (upper == Keyword::K__STRETCH) {
                        mode = 1;
                    } else if (upper == Keyword::K__SQUAREPIXELS) {
                        mode = 2;
                    } else if (upper == Keyword::K__OFF || upper == Keyword::K_OFF) {
                        mode = 0;
                    } else if (upper == Keyword::K__ALL) {
                        mode = 3;
                    } else {
                        sink.Error("Invalid mode '" + tok.text + "' in _ALLOWFULLSCREEN; expected _STRETCH, _SQUAREPIXELS, _OFF, or _ALL", tok.location);
                    }
                }
                if (Match(TokenKind::Comma)) {
                    if (!Check(TokenKind::Eof) && !IsStatementEnd(Peek().kind)) {
                        Token tok = Advance();
                        std::string upper = QBX::String::ToUpper(tok.text);
                        if (upper == Keyword::K__SMOOTH) {
                            smooth = 1;
                        } else if (upper == Keyword::K__OFF || upper == Keyword::K_OFF) {
                            smooth = 0;
                        } else if (upper == Keyword::K__ALL) {
                            smooth = 2;
                        } else {
                            sink.Error("Invalid smoothing flag '" + tok.text + "' in _ALLOWFULLSCREEN; expected _SMOOTH, _OFF, or _ALL", tok.location);
                        }
                    }
                }
                if (!Check(TokenKind::Eof) && !IsStatementEnd(Peek().kind)) {
                    sink.Error("Unexpected token '" + Peek().text + "' in _ALLOWFULLSCREEN", Peek().location);
                }
            }

            stmt->args.push_back(makeFlagLit(mode, id.location));
            stmt->args.push_back(makeFlagLit(smooth, id.location));
            return stmt;
        }
        case BuiltinId::DisplayOrder: {
            auto stmt = std::make_unique<CallStmt>();
            stmt->location = id.location;
            stmt->name = id.text;
            stmt->kind = id.kind;
            stmt->builtinId = id.builtinId;

            auto makeLayerLit = [&](int64_t val, const SourceLocation &loc) {
                auto lit = std::make_unique<IntLiteralExpr>();
                lit->location = loc;
                lit->value = val;
                lit->numericValue = static_cast<long double>(val);
                lit->rawText = std::to_string(val);
                return lit;
            };

            if (!Check(TokenKind::Eof) && !IsStatementEnd(Peek().kind)) {
                do {
                    if (Check(TokenKind::KwExtBuiltin)) {
                        Token tok = Peek();
                        std::string upper = QBX::String::ToUpper(tok.text);
                        if (upper == Keyword::K__SOFTWARE) {
                            Advance();
                            stmt->args.push_back(makeLayerLit(0, tok.location));
                            continue;
                        }
                        if (upper == Keyword::K__HARDWARE) {
                            Advance();
                            stmt->args.push_back(makeLayerLit(1, tok.location));
                            continue;
                        }
                        if (upper == Keyword::K__GLRENDER) {
                            Advance();
                            stmt->args.push_back(makeLayerLit(2, tok.location));
                            continue;
                        }
                        if (upper == Keyword::K__HARDWARE1) {
                            Advance();
                            stmt->args.push_back(makeLayerLit(3, tok.location));
                            continue;
                        }
                        if (tok.builtinId == BuiltinId::None) {
                            Advance();
                            sink.Error("Invalid layer '" + tok.text + "' in _DISPLAYORDER; expected _SOFTWARE, _HARDWARE, _GLRENDER, or _HARDWARE1",
                                       tok.location);
                            stmt->args.push_back(makeLayerLit(0, tok.location));
                            continue;
                        }
                    }
                    stmt->args.push_back(ParseExpr());
                } while (Match(TokenKind::Comma));
            }
            return stmt;
        }
        case BuiltinId::GlRender: {
            auto stmt = std::make_unique<CallStmt>();
            stmt->location = id.location;
            stmt->name = id.text;
            stmt->kind = id.kind;
            stmt->builtinId = id.builtinId;

            auto makeModeLit = [&](int64_t val, const SourceLocation &loc) {
                auto lit = std::make_unique<IntLiteralExpr>();
                lit->location = loc;
                lit->value = val;
                lit->numericValue = static_cast<long double>(val);
                lit->rawText = std::to_string(val);
                return lit;
            };

            if (Check(TokenKind::KwExtBuiltin)) {
                Token tok = Peek();
                std::string upper = QBX::String::ToUpper(tok.text);
                if (upper == Keyword::K__BEHIND) {
                    Advance();
                    stmt->args.push_back(makeModeLit(0, tok.location));
                    return stmt;
                }
                if (upper == Keyword::K__ONTOP) {
                    Advance();
                    stmt->args.push_back(makeModeLit(1, tok.location));
                    return stmt;
                }
                if (upper == Keyword::K__ONLY) {
                    Advance();
                    stmt->args.push_back(makeModeLit(2, tok.location));
                    return stmt;
                }
                if (tok.builtinId == BuiltinId::None) {
                    Advance();
                    sink.Error("Invalid mode '" + tok.text + "' in _GLRENDER; expected _BEHIND, _ONTOP, or _ONLY", tok.location);
                    stmt->args.push_back(makeModeLit(1, tok.location));
                    return stmt;
                }
            }
            if (!Check(TokenKind::Eof) && !IsStatementEnd(Peek().kind)) {
                stmt->args.push_back(ParseExpr());
            } else {
                sink.Error("Expected render mode after _GLRENDER", id.location);
                stmt->args.push_back(makeModeLit(1, id.location));
            }
            return stmt;
        }
        case BuiltinId::Fullscreen: {
            auto stmt = std::make_unique<CallStmt>();
            stmt->location = id.location;
            stmt->name = id.text;
            stmt->kind = id.kind;
            stmt->builtinId = id.builtinId;

            int mode = 0;   // 0 = OFF, 1 = STRETCH, 2 = SQUAREPIXELS
            int smooth = 0; // 0 = OFF, 1 = SMOOTH

            if (!Check(TokenKind::Eof) && !IsStatementEnd(Peek().kind)) {
                if (!Check(TokenKind::Comma)) {
                    Token tok = Advance();
                    std::string text = QBX::String::ToUpper(tok.text);
                    if (text == Keyword::K__STRETCH) {
                        mode = 1;
                    } else if (text == Keyword::K__SQUAREPIXELS) {
                        mode = 2;
                    } else if (text == Keyword::K__OFF || text == Keyword::K_OFF || (tok.kind == TokenKind::IntegerLiteral && tok.numericValue == 0)) {
                        mode = 0;
                    } else {
                        sink.Error("Invalid mode '" + tok.text + "' in _FULLSCREEN; expected _STRETCH, _SQUAREPIXELS, or _OFF", tok.location);
                    }
                }

                if (Match(TokenKind::Comma)) {
                    if (!Check(TokenKind::Eof) && !IsStatementEnd(Peek().kind)) {
                        Token tok = Advance();
                        std::string text = QBX::String::ToUpper(tok.text);
                        if (text == Keyword::K__SMOOTH) {
                            smooth = 1;
                        } else if (text == Keyword::K__OFF || text == Keyword::K_OFF || (tok.kind == TokenKind::IntegerLiteral && tok.numericValue == 0)) {
                            smooth = 0;
                        } else {
                            sink.Error("Invalid smoothing flag '" + tok.text + "' in _FULLSCREEN; expected _SMOOTH or _OFF", tok.location);
                        }
                    }
                }
                if (!Check(TokenKind::Eof) && !IsStatementEnd(Peek().kind)) {
                    sink.Error("Unexpected token '" + Peek().text + "' in _FULLSCREEN", Peek().location);
                }
            }

            auto modeExpr = std::make_unique<IntLiteralExpr>();
            modeExpr->value = mode;
            modeExpr->numericValue = mode;
            modeExpr->rawText = std::to_string(mode);
            stmt->args.push_back(std::move(modeExpr));

            auto smoothExpr = std::make_unique<IntLiteralExpr>();
            smoothExpr->value = smooth;
            smoothExpr->numericValue = smooth;
            smoothExpr->rawText = std::to_string(smooth);
            stmt->args.push_back(std::move(smoothExpr));

            return stmt;
        }
        case BuiltinId::ControlChr: {
            auto stmt = std::make_unique<CallStmt>();
            stmt->location = id.location;
            stmt->name = id.text;
            stmt->kind = id.kind;
            stmt->builtinId = id.builtinId;
            auto addIntLiteral = [&](int64_t value) {
                auto lit = std::make_unique<IntLiteralExpr>();
                lit->location = id.location;
                lit->value = value;
                stmt->args.push_back(std::move(lit));
            };
            if (Check(TokenKind::KwOff)) {
                Advance();
                addIntLiteral(1);
            } else if (Check(TokenKind::KwOn)) {
                Advance();
                addIntLiteral(0);
            } else if (isExprStart(Peek().kind)) {
                stmt->args.push_back(ParseExpr());
            } else {
                addIntLiteral(0);
            }
            return stmt;
        }
        case BuiltinId::MemCopy: {
            // _MEMCOPY src, srcOffset, size TO dst, dstOffset
            auto stmt = std::make_unique<CallStmt>();
            stmt->location = id.location;
            stmt->name = id.text;
            stmt->kind = id.kind;
            stmt->builtinId = id.builtinId;
            stmt->args.push_back(ParseExpr()); // src mem block
            if (Match(TokenKind::Comma)) {
                stmt->args.push_back(ParseExpr());
            } // srcOffset
            if (Match(TokenKind::Comma)) {
                stmt->args.push_back(ParseExpr());
            } // size
            Match(TokenKind::KwTo);            // TO
            stmt->args.push_back(ParseExpr()); // dst mem block
            if (Match(TokenKind::Comma)) {
                stmt->args.push_back(ParseExpr());
            } // dstOffset
            return stmt;
        }
        case BuiltinId::MemPut: {
            auto stmt = std::make_unique<CallStmt>();
            stmt->location = id.location;
            stmt->name = id.text;
            stmt->kind = id.kind;
            stmt->builtinId = id.builtinId;
            stmt->args.push_back(ParseExpr());
            if (Match(TokenKind::Comma)) {
                stmt->args.push_back(ParseExpr());
            }
            if (Match(TokenKind::Comma)) {
                auto srcVal = ParseExpr();
                if (Match(TokenKind::KwAs)) {
                    auto castExpr = std::make_unique<CastExpr>();
                    castExpr->location = Peek().location;
                    castExpr->targetType = ParseTypeRef();
                    castExpr->inner = std::move(srcVal);
                    stmt->args.push_back(std::move(castExpr));
                } else {
                    stmt->args.push_back(std::move(srcVal));
                }
            }
            return stmt;
        }
        case BuiltinId::Name: {
            auto stmt = std::make_unique<CallStmt>();
            stmt->location = id.location;
            stmt->name = id.text;
            stmt->kind = id.kind;
            stmt->builtinId = id.builtinId;

            if (Check(TokenKind::Eof) || Check(TokenKind::Newline) || Check(TokenKind::Colon)) {
                sink.Error("expected source path in NAME", Peek().location);
                return stmt;
            }
            stmt->args.push_back(ParseExpr());

            if (!Match(TokenKind::KwAs)) {
                sink.Error("expected AS in NAME statement", Peek().location);
                return stmt;
            }

            if (Check(TokenKind::Eof) || Check(TokenKind::Newline) || Check(TokenKind::Colon)) {
                sink.Error("expected destination path in NAME", Peek().location);
                return stmt;
            }
            stmt->args.push_back(ParseExpr());
            return stmt;
        }
        case BuiltinId::MapTriangle:
            return ParseMapTriangle();
        case BuiltinId::MapUnicode: {
            auto stmt = std::make_unique<CallStmt>();
            stmt->location = id.location;
            stmt->name = id.text;
            stmt->kind = id.kind;
            stmt->builtinId = id.builtinId;
            stmt->args.push_back(ParseExpr());
            if (Match(TokenKind::KwTo) || Match(TokenKind::Comma)) {
                stmt->args.push_back(ParseExpr());
            } else {
                sink.Error("expected 'TO' in _MAPUNICODE", Peek().location);
            }
            return stmt;
        }
        case BuiltinId::CapsLock:
        case BuiltinId::NumLock:
        case BuiltinId::ScrollLock: {
            auto stmt = std::make_unique<CallStmt>();
            stmt->location = id.location;
            stmt->name = id.text;
            stmt->kind = id.kind;
            stmt->builtinId = id.builtinId;
            int64_t mode = 0; // _TOGGLE / default
            if (Check(TokenKind::KwOn)) {
                Advance();
                mode = 1;
            } else if (Check(TokenKind::KwOff)) {
                Advance();
                mode = 2;
            } else if (Peek().kind == TokenKind::KwExtBuiltin && QBX::String::ToUpper(Peek().text) == Keyword::K__TOGGLE) {
                Advance();
                mode = 0;
            } else if (isExprStart(Peek().kind)) {
                stmt->args.push_back(ParseExpr());
                return stmt;
            }
            auto lit = std::make_unique<IntLiteralExpr>();
            lit->location = id.location;
            lit->value = mode;
            stmt->args.push_back(std::move(lit));
            return stmt;
        }
        case BuiltinId::PrintMode: {
            auto stmt = std::make_unique<CallStmt>();
            stmt->location = id.location;
            stmt->name = id.text;
            stmt->kind = id.kind;
            stmt->builtinId = id.builtinId;
            if (isExprStart(Peek().kind)) {
                stmt->args.push_back(ParseExpr());
                if (Match(TokenKind::Comma)) {
                    stmt->args.push_back(ParseExpr());
                }
            } else {
                sink.Error("expected mode expression in _PRINTMODE", Peek().location);
            }
            return stmt;
        }
        case BuiltinId::MouseHide: {
            auto stmt = std::make_unique<CallStmt>();
            stmt->location = id.location;
            stmt->name = id.text;
            stmt->kind = id.kind;
            stmt->builtinId = id.builtinId;
            int64_t mode = 0; // 0 = normal hide, 1 = _DISABLE
            if (Peek().kind == TokenKind::KwExtBuiltin && QBX::String::ToUpper(Peek().text) == Keyword::K__DISABLE) {
                Advance();
                mode = 1;
            }
            auto lit = std::make_unique<IntLiteralExpr>();
            lit->location = id.location;
            lit->value = mode;
            stmt->args.push_back(std::move(lit));
            return stmt;
        }
        case BuiltinId::MouseCursor: {
            auto stmt = std::make_unique<CallStmt>();
            stmt->location = id.location;
            stmt->name = id.text;
            stmt->kind = id.kind;
            stmt->builtinId = id.builtinId;
            stmt->args.push_back(ParseExpr());
            if (Match(TokenKind::Comma)) {
                Expect(TokenKind::LParen, "expected '(' for hotspot coordinates in _MOUSECURSOR");
                stmt->args.push_back(ParseExpr());
                Expect(TokenKind::Comma, "expected ',' between hotspot coordinates in _MOUSECURSOR");
                stmt->args.push_back(ParseExpr());
                Expect(TokenKind::RParen, "expected ')' after hotspot coordinates in _MOUSECURSOR");
            }
            return stmt;
        }
        case BuiltinId::WindowSizeLimit: {
            auto stmt = std::make_unique<CallStmt>();
            stmt->location = id.location;
            stmt->name = id.text;
            stmt->kind = id.kind;
            stmt->builtinId = id.builtinId;

            bool hasMin = false;
            std::unique_ptr<Expr> minW, minH;
            if (Match(TokenKind::LParen)) {
                hasMin = true;
                minW = ParseExpr();
                Expect(TokenKind::Comma, "expected ',' between min width and min height in _WINDOWSIZELIMIT");
                minH = ParseExpr();
                Expect(TokenKind::RParen, "expected ')' after min dimensions in _WINDOWSIZELIMIT");
            }

            bool hasMax = false;
            std::unique_ptr<Expr> maxW, maxH;
            if (Match(TokenKind::Minus)) {
                Expect(TokenKind::LParen, "expected '(' after '-' in _WINDOWSIZELIMIT");
                hasMax = true;
                maxW = ParseExpr();
                Expect(TokenKind::Comma, "expected ',' between max width and max height in _WINDOWSIZELIMIT");
                maxH = ParseExpr();
                Expect(TokenKind::RParen, "expected ')' after max dimensions in _WINDOWSIZELIMIT");
            }

            auto makeIntLit = [&](int64_t val) {
                auto lit = std::make_unique<IntLiteralExpr>();
                lit->location = id.location;
                lit->value = val;
                return lit;
            };

            stmt->args.push_back(makeIntLit(hasMin ? 1 : 0));
            stmt->args.push_back(hasMin ? std::move(minW) : makeIntLit(0));
            stmt->args.push_back(hasMin ? std::move(minH) : makeIntLit(0));
            stmt->args.push_back(makeIntLit(hasMax ? 1 : 0));
            stmt->args.push_back(hasMax ? std::move(maxW) : makeIntLit(0));
            stmt->args.push_back(hasMax ? std::move(maxH) : makeIntLit(0));

            return stmt;
        }
        default:
            break;
        }

        ExprPtr head;
        auto var = std::make_unique<VariableExpr>();
        var->location = id.location;
        var->name = id.text;
        var->tokenKind = id.kind;
        var->builtinId = id.builtinId;
        head = ParsePostfix(std::move(var));

        if (Check(TokenKind::Colon) && isAtLineStart) {
            auto stmt = std::make_unique<LabelStmt>();
            stmt->location = id.location;
            std::string fullName;
            Expr *curr = head.get();
            while (auto *mem = dynamic_cast<MemberExpr *>(curr)) {
                fullName = "." + mem->member + fullName;
                curr = mem->object.get();
            }
            if (auto *v = dynamic_cast<VariableExpr *>(curr)) {
                fullName = v->name + fullName;
            } else {
                // Should not happen for a label
            }
            stmt->label = fullName;
            Advance(); // consume Colon
            return stmt;
        }

        if (Match(TokenKind::Eq)) {
            auto stmt = std::make_unique<AssignStmt>();
            stmt->location = id.location;
            stmt->lvalue = std::move(head);
            stmt->rvalue = ParseExpr();
            if (isExprStart(Peek().kind) && !IsStatementSeparator(Peek().kind)) {
                sink.Error("expected operator or separator before expression", Peek().location);
            }
            return stmt;
        }

        auto stmt = std::make_unique<CallStmt>();
        stmt->location = id.location;
        stmt->name = id.text;
        stmt->kind = id.kind;
        stmt->builtinId = id.builtinId;

        auto checkTrailing = [&]() {
            if (isExprStart(Peek().kind) && !IsStatementSeparator(Peek().kind)) {
                sink.Error("expected operator or separator before expression", Peek().location);
            }
        };

        // Dotted identifier at statement level (e.g. IF ... THEN summer.day).
        // summer.day(27) is parsed as an IndexExpr whose object is a MemberExpr.
        if (auto *idx = dynamic_cast<IndexExpr *>(head.get())) {
            if (auto *member = dynamic_cast<MemberExpr *>(idx->object.get())) {
                if (auto *objVar = dynamic_cast<VariableExpr *>(member->object.get())) {
                    stmt->name = objVar->name + "." + member->member;
                    for (ExprPtr &arg : idx->indices) {
                        stmt->args.push_back(std::move(arg));
                    }
                    while (Match(TokenKind::Comma)) {
                        stmt->args.push_back(ParseExpr());
                    }
                    checkTrailing();
                    return stmt;
                }
            }
        }
        if (auto *member = dynamic_cast<MemberExpr *>(head.get())) {
            if (auto *objVar = dynamic_cast<VariableExpr *>(member->object.get())) {
                stmt->name = objVar->name + "." + member->member;
                if (isExprStart(Peek().kind)) {
                    do {
                        stmt->args.push_back(ParseExpr());
                    } while (Match(TokenKind::Comma));
                }
                checkTrailing();
                return stmt;
            }
        }

        if (auto *call = dynamic_cast<CallExpr *>(head.get())) {
            stmt->name = call->name;
            stmt->kind = call->tokenKind;
            stmt->builtinId = call->builtinId;
            if (!call->args.empty() && IsBinaryOp(Peek().kind)) {
                ExprPtr mergedArg = std::move(call->args.back());
                while (IsBinaryOp(Peek().kind)) {
                    Token opTok = Advance();
                    auto bin = std::make_unique<BinaryExpr>();
                    bin->location = opTok.location;
                    bin->op = opTok.kind;
                    bin->left = std::move(mergedArg);
                    bin->right = ParseExprPrec(OperatorPrecedence(opTok.kind) + 1);
                    mergedArg = std::move(bin);
                }
                call->args.back() = std::move(mergedArg);
            }
            for (ExprPtr &arg : call->args) {
                stmt->args.push_back(std::move(arg));
            }
            while (Match(TokenKind::Comma)) {
                if (Check(TokenKind::Comma) || Check(TokenKind::RParen) || Check(TokenKind::Newline) || Check(TokenKind::Colon) || Check(TokenKind::Eof)) {
                    stmt->args.push_back(nullptr);
                } else {
                    stmt->args.push_back(ParseExpr());
                }
            }
        } else if (Match(TokenKind::LParen)) {
            if (!Check(TokenKind::RParen)) {
                do {
                    if (Check(TokenKind::Comma) || Check(TokenKind::RParen)) {
                        stmt->args.push_back(nullptr);
                    } else {
                        stmt->args.push_back(ParseExpr());
                    }
                } while (Match(TokenKind::Comma));
            }
            Expect(TokenKind::RParen, "expected ')' after call args");
            while (Match(TokenKind::Comma)) {
                if (Check(TokenKind::Comma) || Check(TokenKind::Newline) || Check(TokenKind::Colon) || Check(TokenKind::Eof)) {
                    stmt->args.push_back(nullptr);
                } else {
                    stmt->args.push_back(ParseExpr());
                }
            }
        } else if (isExprStart(Peek().kind) || Check(TokenKind::Comma)) {
            while (true) {
                if (Check(TokenKind::Eof) || Check(TokenKind::Newline) || Check(TokenKind::Colon)) {
                    break;
                }
                if (Match(TokenKind::Comma)) {
                    auto zero = std::make_unique<IntLiteralExpr>();
                    zero->location = id.location;
                    zero->value = 0;
                    stmt->args.push_back(std::move(zero));
                    continue;
                }
                stmt->args.push_back(ParseExpr());
                if (!Match(TokenKind::Comma)) {
                    break;
                }
            }
        }
        checkTrailing();
        return stmt;
    }

    inline StmtPtr Parser::ParsePen() {
        Token start = Advance(); // consume PEN
        auto stmt = std::make_unique<CallStmt>();
        stmt->location = start.location;
        stmt->name = KeywordName(TokenKind::KwPen);
        stmt->kind = TokenKind::KwPen;
        stmt->builtinId = BuiltinId::Pen;

        int64_t mode = -1;
        if (Match(TokenKind::KwOn)) {
            mode = 1;
        } else if (Match(TokenKind::KwOff)) {
            mode = 0;
        } else if (Match(TokenKind::KwStop)) {
            mode = 2;
        } else {
            sink.Error("Expected ON, OFF, or STOP after PEN", Peek().location);
            while (!Check(TokenKind::Eof) && !IsStatementEnd(Peek().kind)) {
                Advance();
            }
            mode = 0;
        }

        auto lit = std::make_unique<IntLiteralExpr>();
        lit->location = start.location;
        lit->value = mode;
        stmt->args.push_back(std::move(lit));
        return stmt;
    }

    inline StmtPtr Parser::ParseStrig() {
        Token start = Advance(); // consume STRIG
        auto stmt = std::make_unique<CallStmt>();
        stmt->location = start.location;
        stmt->name = start.text;
        stmt->kind = start.kind;
        stmt->builtinId = BuiltinId::Strig;

        ExprPtr idxExpr;
        if (Match(TokenKind::LParen)) {
            idxExpr = ParseExpr();
            Expect(TokenKind::RParen, "expected ')' after STRIG trigger index");
        } else {
            auto lit = std::make_unique<IntLiteralExpr>();
            lit->location = start.location;
            lit->value = -1;
            idxExpr = std::move(lit);
        }

        int64_t mode = 0;
        if (Match(TokenKind::KwOn)) {
            mode = 1;
        } else if (Match(TokenKind::KwOff)) {
            mode = 0;
        } else if (Match(TokenKind::KwStop)) {
            mode = 2;
        } else {
            sink.Error("Expected ON, OFF, or STOP after STRIG", Peek().location);
        }

        auto modeLit = std::make_unique<IntLiteralExpr>();
        modeLit->location = start.location;
        modeLit->value = mode;
        stmt->args.push_back(std::move(idxExpr));
        stmt->args.push_back(std::move(modeLit));
        return stmt;
    }

    inline StmtPtr Parser::ParseOpaqueStmt(std::string_view name) {
        // TODO: parse full syntax for this statement (e.g. CIRCLE, PSET, _PUTIMAGE).
        // For now, slurp all tokens until end-of-statement so the rest of the parse
        // is not disrupted.
        Token start = Advance();
        auto stmt = std::make_unique<CallStmt>();
        stmt->location = start.location;
        stmt->name = name;
        stmt->kind = start.kind;
        stmt->builtinId = start.builtinId;
        while (!Check(TokenKind::Eof) && !IsStatementEnd(Peek().kind)) {
            Advance();
        }
        return stmt;
    }

    inline StmtPtr Parser::ParseGosub() {
        Token start = Advance(); // consume GOSUB
        auto stmt = std::make_unique<GosubStmt>();
        stmt->location = start.location;
        Token targetTok = Peek();
        if (targetTok.kind == TokenKind::IntegerLiteral || targetTok.kind == TokenKind::FloatLiteral) {
            stmt->label = Advance().text;
        } else if (IsNameToken(targetTok)) {
            stmt->label = ParseDottedName(Advance());
        } else {
            sink.Error("expected label or line number after GOSUB", targetTok.location);
        }
        return stmt;
    }

    inline StmtPtr Parser::ParseReturn() {
        Token start = Advance(); // consume RETURN
        auto stmt = std::make_unique<ReturnStmt>();
        stmt->location = start.location;
        Token next = Peek();
        if (next.kind == TokenKind::IntegerLiteral || next.kind == TokenKind::FloatLiteral) {
            stmt->label = Advance().text;
        } else if (IsNameToken(next)) {
            stmt->label = ParseDottedName(Advance());
        }
        return stmt;
    }

    inline StmtPtr Parser::ParseLet() {
        Advance(); // consume LET
        return ParseAssignOrCall();
    }

    inline StmtPtr Parser::ParseKeywordCallStmt(std::string_view name) {
        Token start = Advance();
        auto stmt = std::make_unique<CallStmt>();
        stmt->location = start.location;
        stmt->name = name;
        stmt->kind = start.kind;
        stmt->builtinId = start.builtinId;

        while (!Check(TokenKind::Eof) && !IsStatementEnd(Peek().kind)) {
            if (Match(TokenKind::Comma)) {
                auto zero = std::make_unique<IntLiteralExpr>();
                zero->location = start.location;
                zero->value = 0;
                stmt->args.push_back(std::move(zero));
                continue;
            }
            stmt->args.push_back(ParseExpr());
            if (!Match(TokenKind::Comma)) {
                break;
            }
        }

        return stmt;
    }

    inline StmtPtr Parser::ParseSound() {
        Token start = Advance(); // consume SOUND
        auto stmt = std::make_unique<CallStmt>();
        stmt->location = start.location;
        stmt->name = KeywordName(TokenKind::KwSound);
        stmt->kind = start.kind;
        stmt->builtinId = start.builtinId;

        if ((Check(TokenKind::Identifier) || Check(TokenKind::KwExtBuiltin)) && QBX::String::ToUpper(Peek().text) == Keyword::K_WAIT) {
            Advance();
            stmt->builtinId = BuiltinId::SoundWait;
            return stmt;
        }
        if (Check(TokenKind::KwResume)) {
            Advance();
            stmt->builtinId = BuiltinId::SoundResume;
            return stmt;
        }

        while (!Check(TokenKind::Eof) && !IsStatementEnd(Peek().kind)) {
            if (Match(TokenKind::Comma)) {
                auto zero = std::make_unique<IntLiteralExpr>();
                zero->location = start.location;
                zero->value = 0;
                stmt->args.push_back(std::move(zero));
                continue;
            }
            stmt->args.push_back(ParseExpr());
            if (!Match(TokenKind::Comma)) {
                break;
            }
        }
        return stmt;
    }

    inline StmtPtr Parser::ParseShell() {
        Token start = Advance(); // consume SHELL
        auto stmt = std::make_unique<CallStmt>();
        stmt->location = start.location;
        stmt->name = KeywordName(TokenKind::KwShell);
        stmt->kind = start.kind;
        stmt->builtinId = start.builtinId;

        // Optional leading modifiers: _DONTWAIT and _HIDE may appear before the command.
        while (true) {
            if (Match(TokenKind::KwDontWait)) {
                stmt->flags |= 0x01;
            } else if (Match(TokenKind::KwHide)) {
                stmt->flags |= 0x02;
            } else {
                break;
            }
        }

        if (!Check(TokenKind::Eof) && !IsStatementEnd(Peek().kind)) {
            stmt->args.push_back(ParseExpr());

            // Optional trailing modifiers: SHELL command, _DONTWAIT, _HIDE
            if (Match(TokenKind::Comma)) {
                while (true) {
                    if (Match(TokenKind::KwDontWait)) {
                        stmt->flags |= 0x01;
                    } else if (Match(TokenKind::KwHide)) {
                        stmt->flags |= 0x02;
                    } else {
                        break;
                    }
                    (void)Match(TokenKind::Comma);
                }
            }
        }

        return stmt;
    }

    inline StmtPtr Parser::ParseRandomize() {
        Token start = Advance(); // consume RANDOMIZE
        auto stmt = std::make_unique<CallStmt>();
        stmt->location = start.location;
        stmt->name = KeywordName(TokenKind::KwRandomize);
        stmt->kind = start.kind;
        stmt->builtinId = start.builtinId;

        if (Match(TokenKind::KwUsing)) {
            stmt->flags |= 0x01;
        }

        if (!Check(TokenKind::Eof) && !IsStatementEnd(Peek().kind)) {
            stmt->args.push_back(ParseExpr());
        }

        return stmt;
    }

    inline StmtPtr Parser::ParseColor() {
        Token start = Advance();
        auto stmt = std::make_unique<CallStmt>();
        stmt->location = start.location;
        stmt->name = KeywordName(TokenKind::KwColor);
        stmt->kind = start.kind;
        stmt->builtinId = start.builtinId;

        while (!Check(TokenKind::Eof) && !IsStatementEnd(Peek().kind)) {
            if (Check(TokenKind::Comma)) {
                Advance();
                stmt->args.push_back(nullptr);
                continue;
            }
            stmt->args.push_back(ParseExpr());
            if (!Match(TokenKind::Comma)) {
                break;
            }
        }

        return stmt;
    }

    inline StmtPtr Parser::ParseScreen() {
        Token start = Advance();
        auto stmt = std::make_unique<CallStmt>();
        stmt->location = start.location;
        stmt->name = KeywordName(TokenKind::KwScreen);
        stmt->kind = start.kind;
        stmt->builtinId = start.builtinId;

        uint32_t position = 0;
        while (!Check(TokenKind::Eof) && !IsStatementEnd(Peek().kind) && position < 4) {
            if (Check(TokenKind::Comma)) {
                Advance();
                stmt->args.push_back(nullptr);
                ++position;
                continue;
            }
            stmt->args.push_back(ParseExpr());
            ++position;
            if (!Match(TokenKind::Comma)) {
                break;
            }
        }

        while (stmt->args.size() < 4) {
            stmt->args.push_back(nullptr);
        }

        return stmt;
    }

    inline StmtPtr Parser::ParseMapTriangle() {
        Token start = previous; // _MAPTRIANGLE already consumed.
        auto stmt = std::make_unique<MapTriangleStmt>();
        stmt->location = start.location;

        auto isFlag = [&](std::string_view name) -> bool { return Peek().kind == TokenKind::KwExtBuiltin && QBX::String::ToUpper(Peek().text) == name; };

        // Leading option flags.
        while (true) {
            if (isFlag(Keyword::K__SEAMLESS)) {
                stmt->seamless = true;
                Advance();
            } else if (isFlag(Keyword::K__CLOCKWISE)) {
                stmt->cull = MapTriangleStmt::Cull::Clockwise;
                Advance();
            } else if (isFlag(Keyword::K__ANTICLOCKWISE)) {
                stmt->cull = MapTriangleStmt::Cull::Anticlockwise;
                Advance();
            } else {
                break;
            }
        }

        // Source triangle: (x,y)-(x,y)-(x,y)
        for (std::size_t i = 0; i < 3; ++i) {
            if (i > 0) {
                Expect(TokenKind::Minus, "expected '-' between _MAPTRIANGLE source coordinates");
            }
            stmt->source[i] = ParseMapPoint(false);
        }

        Expect(TokenKind::Comma, "expected ',' before source image handle in _MAPTRIANGLE");
        stmt->sourceImage = ParseExpr();

        if (!Match(TokenKind::KwTo)) {
            sink.Error("expected TO in _MAPTRIANGLE", Peek().location);
            return stmt;
        }

        // Destination triangle: (x,y[,z])-(x,y[,z])-(x,y[,z])
        for (std::size_t i = 0; i < 3; ++i) {
            if (i > 0) {
                Expect(TokenKind::Minus, "expected '-' between _MAPTRIANGLE destination coordinates");
            }
            stmt->dest[i] = ParseMapPoint(true);
        }

        auto parseSmooth = [&]() -> bool {
            if (isFlag(Keyword::K__SMOOTH)) {
                stmt->smooth = MapTriangleStmt::Smooth::Smooth;
                Advance();
                return true;
            }
            if (isFlag(Keyword::K__SMOOTHSHRUNK)) {
                stmt->smooth = MapTriangleStmt::Smooth::SmoothShrunk;
                Advance();
                return true;
            }
            if (isFlag(Keyword::K__SMOOTHSTRETCHED)) {
                stmt->smooth = MapTriangleStmt::Smooth::SmoothStretched;
                Advance();
                return true;
            }
            return false;
        };

        if (Match(TokenKind::Comma)) {
            if (Check(TokenKind::Comma)) {
                // Empty destination handle: , , _SMOOTH
                Advance();
                parseSmooth();
            } else if (!parseSmooth()) {
                stmt->destImage = ParseExpr();
                if (Match(TokenKind::Comma)) {
                    parseSmooth();
                }
            }
        }

        return stmt;
    }

    inline MapPoint Parser::ParseMapPoint(bool allowZ) {
        MapPoint p;
        p.step = Match(TokenKind::KwStep);
        Expect(TokenKind::LParen, "expected '(' in _MAPTRIANGLE coordinate");
        p.x = ParseExpr();
        Expect(TokenKind::Comma, "expected ',' in _MAPTRIANGLE coordinate");
        p.y = ParseExpr();
        if (allowZ && Match(TokenKind::Comma)) {
            p.z = ParseExpr();
            p.hasZ = true;
        }
        Expect(TokenKind::RParen, "expected ')' in _MAPTRIANGLE coordinate");
        return p;
    }

    inline StmtPtr Parser::ParsePutImage() {
        Token start = previous; // _PUTIMAGE already consumed.
        auto stmt = std::make_unique<PutImageStmt>();
        stmt->location = start.location;

        auto isSmooth = [&]() -> bool { return Peek().kind == TokenKind::KwExtBuiltin && QBX::String::ToUpper(Peek().text) == Keyword::K__SMOOTH; };
        auto isEnd = [&]() -> bool { return Check(TokenKind::Eof) || Check(TokenKind::Newline) || Check(TokenKind::Colon); };

        // Optional destination rectangle: [STEP] (dx1, dy1) [- [STEP] (dx2, dy2)]
        bool leadingStep = Match(TokenKind::KwStep);
        if (Check(TokenKind::LParen)) {
            stmt->destStart = ParseCoordinate("_PUTIMAGE destination start");
            stmt->destStart.step = leadingStep || stmt->destStart.step;
            stmt->destCoordGiven = true;
            if (Match(TokenKind::Minus)) {
                stmt->destEnd = ParseCoordinate("_PUTIMAGE destination end");
                stmt->destEnd.step = stmt->destEnd.step || false; // step handled by ParseCoordinate
                stmt->destRectGiven = true;
            }
            // A destination rectangle must be followed by a comma if there are more arguments.
            if (!Match(TokenKind::Comma)) {
                return stmt;
            }
        } else if (leadingStep) {
            sink.Error("expected coordinate after STEP in _PUTIMAGE", Peek().location);
            return stmt;
        }

        // Optional source handle. If the destination rectangle was omitted, the
        // leading comma is optional, so consume it if present.
        if (isEnd()) {
            return stmt;
        }
        if (isSmooth()) {
            stmt->smooth = true;
            Advance();
            return stmt;
        }
        if (Check(TokenKind::Comma)) {
            Advance(); // omitted destination-rectangle delimiter
        }
        if (!Check(TokenKind::Comma) && !isEnd() && !isSmooth()) {
            stmt->sourceHandle = ParseExpr();
        }
        if (!Match(TokenKind::Comma) || isEnd()) {
            return stmt;
        }

        // Optional destination handle.
        if (isSmooth()) {
            stmt->smooth = true;
            Advance();
            return stmt;
        }
        if (!Check(TokenKind::Comma) && !isEnd()) {
            stmt->destHandle = ParseExpr();
        }
        if (!Match(TokenKind::Comma) || isEnd()) {
            return stmt;
        }

        // Optional source rectangle and/or _SMOOTH.
        if (isSmooth()) {
            stmt->smooth = true;
            Advance();
            return stmt;
        }
        if (Check(TokenKind::KwStep) || Check(TokenKind::LParen)) {
            stmt->sourceStart = ParseCoordinate("_PUTIMAGE source start");
            stmt->sourceCoordGiven = true;
            if (Match(TokenKind::Minus)) {
                stmt->sourceEnd = ParseCoordinate("_PUTIMAGE source end");
                stmt->sourceRectGiven = true;
            }
        }
        if (Match(TokenKind::Comma) && isSmooth()) {
            stmt->smooth = true;
            Advance();
        } else if (isSmooth()) {
            stmt->smooth = true;
            Advance();
        }

        return stmt;
    }

    inline ExprPtr Parser::ParseExpr() {
        return ParseExprPrec(1);
    }

    inline ExprPtr Parser::ParseExprPrec(int minPrec) {
        ExprPtr left = ParseUnary();
        if (!left)
            return nullptr;

        while (true) {
            Token op = Peek();
            if (!IsBinaryOp(op.kind))
                break;
            int prec = OperatorPrecedence(op.kind);
            if (prec < minPrec)
                break;
            Advance();
            int nextMinPrec = prec + 1;
            if (op.kind == TokenKind::Caret) {
                nextMinPrec = prec; // ^ is right-associative in QB64-PE.
            }
            ExprPtr right = ParseExprPrec(nextMinPrec);
            auto bin = std::make_unique<BinaryExpr>();
            bin->location = op.location;
            bin->op = op.kind;
            bin->left = std::move(left);
            bin->right = std::move(right);
            left = std::move(bin);
        }
        return left;
    }

    inline ExprPtr Parser::ParseUnary() {
        if (Check(TokenKind::KwNot) || Check(TokenKind::KwExtNegate)) {
            Token op = Advance();
            auto un = std::make_unique<UnaryExpr>();
            un->location = op.location;
            un->op = op.kind;
            // QB precedence: NOT/_NEGATE bind lower than arithmetic/comparison,
            // but higher than AND/OR family.
            un->operand = ParseExprPrec(OperatorPrecedence(TokenKind::Eq));
            return un;
        }
        if (Check(TokenKind::Plus) || Check(TokenKind::Minus)) {
            Token op = Advance();
            // QB precedence: exponentiation binds tighter than unary operators.
            ExprPtr operand = ParseExprPrec(OperatorPrecedence(TokenKind::Caret));

            // Fold unary +/- into numeric literals so their typed value reflects
            // the sign (e.g. -32768 is INTEGER, not -(Long 32768)).
            if (op.kind == TokenKind::Minus) {
                if (auto *lit = dynamic_cast<IntLiteralExpr *>(operand.get())) {
                    lit->location = op.location;
                    lit->numericValue = -lit->numericValue;
                    lit->value = static_cast<int64_t>(-static_cast<uint64_t>(lit->value));
                    lit->rawText = "-" + lit->rawText;
                    return operand;
                }
                if (auto *flit = dynamic_cast<FloatLiteralExpr *>(operand.get())) {
                    flit->location = op.location;
                    flit->value = -flit->value;
                    flit->rawText = "-" + flit->rawText;
                    return operand;
                }
            } else if (op.kind == TokenKind::Plus) {
                if (auto *lit = dynamic_cast<IntLiteralExpr *>(operand.get())) {
                    lit->location = op.location;
                    return operand;
                }
                if (auto *flit = dynamic_cast<FloatLiteralExpr *>(operand.get())) {
                    flit->location = op.location;
                    return operand;
                }
            }

            auto un = std::make_unique<UnaryExpr>();
            un->location = op.location;
            un->op = op.kind;
            un->operand = std::move(operand);
            return un;
        }
        return ParsePrimary();
    }

    inline ExprPtr Parser::ParsePostfix(ExprPtr base) {
        while (base) {
            if (Match(TokenKind::LParen)) {
                if (auto *var = dynamic_cast<VariableExpr *>(base.get())) {
                    if (var->builtinId == BuiltinId::Len) {
                        base = ParseLenArgs(*var);
                        continue;
                    }
                    if (var->builtinId == BuiltinId::MemGet) {
                        base = ParseMemGetArgs(*var);
                        continue;
                    }
                    if (var->builtinId == BuiltinId::MkString) {
                        base = ParseMkArgs(*var);
                        continue;
                    }
                    if (var->builtinId == BuiltinId::Cv) {
                        base = ParseCvArgs(*var);
                        continue;
                    }
                    if (var->builtinId == BuiltinId::Val) {
                        base = ParseValArgs(*var);
                        continue;
                    }
                }
                std::vector<ExprPtr> args;
                if (!Check(TokenKind::RParen)) {
                    do {
                        if (Check(TokenKind::Comma) || Check(TokenKind::RParen)) {
                            args.push_back(nullptr);
                        } else {
                            Match(TokenKind::Hash); // Optional # for file numbers (e.g. INPUT$(128, #1))
                            args.push_back(ParseExpr());
                        }
                    } while (Match(TokenKind::Comma));
                }
                Expect(TokenKind::RParen, "expected ')' after arguments");

                if (auto *member = dynamic_cast<MemberExpr *>(base.get())) {
                    auto index = std::make_unique<IndexExpr>();
                    index->location = member->location;
                    index->object = std::move(base);
                    index->indices = std::move(args);
                    base = std::move(index);
                    continue;
                }

                if (auto *var = dynamic_cast<VariableExpr *>(base.get())) {
                    if (!args.empty() && Match(TokenKind::Dot)) {
                        auto index = std::make_unique<IndexExpr>();
                        index->location = var->location;
                        index->name = var->name;
                        index->indices = std::move(args);

                        Token memberTok = Peek();
                        if (IsNameToken(memberTok) || memberTok.kind == TokenKind::KwExtBuiltin) {
                            Advance();
                        } else {
                            sink.Error("expected member name after '.'", memberTok.location);
                        }
                        auto member = std::make_unique<MemberExpr>();
                        member->location = memberTok.location;
                        member->object = std::move(index);
                        member->member = memberTok.text;
                        base = std::move(member);
                        continue;
                    }

                    auto call = std::make_unique<CallExpr>();
                    call->location = var->location;
                    call->name = var->name;
                    call->tokenKind = var->tokenKind;
                    call->builtinId = var->builtinId;
                    call->args = std::move(args);
                    base = std::move(call);
                    continue;
                }
                sink.Error("unexpected postfix arguments", Peek().location);
                return base;
            }

            if (Peek().kind == TokenKind::FloatLiteral && !Peek().text.empty() && Peek().text[0] == '.') {
                if (Peek().location.offset != current.location.offset + current.location.length) {
                    break;
                }
                if (!dynamic_cast<VariableExpr *>(base.get()) && !dynamic_cast<MemberExpr *>(base.get())) {
                    break;
                }
                Token floatTok = Advance();
                auto member = std::make_unique<MemberExpr>();
                member->location = floatTok.location;
                member->object = std::move(base);
                member->member = floatTok.text.substr(1);
                if (IsNameToken(Peek())) {
                    member->member += Advance().text;
                }
                base = std::move(member);
                continue;
            }

            if (Match(TokenKind::Dot)) {
                Token memberTok = Peek();
                bool isNonMemberToken = Check(TokenKind::LParen) || Check(TokenKind::RParen) || Check(TokenKind::Comma) || Check(TokenKind::KwAs) ||
                                        Check(TokenKind::Eq) || Check(TokenKind::KwTo) || Check(TokenKind::Eof) || Check(TokenKind::Newline) ||
                                        Check(TokenKind::Colon) || Check(TokenKind::Semicolon) || Check(TokenKind::Hash);
                if (!isNonMemberToken) {
                    Advance();
                } else {
                    sink.Error("expected member name after '.'", memberTok.location);
                }
                auto member = std::make_unique<MemberExpr>();
                member->location = memberTok.location;
                member->object = std::move(base);
                member->member = memberTok.text;
                base = std::move(member);
                continue;
            }

            // `expr AS type` — expression-level type cast (e.g. `300.5 AS INTEGER`).
            // Handled here as a postfix operator so it binds tighter than arithmetic.
            if (IsCastTypeFollowing()) {
                SourceLocation asLoc = Peek().location;
                Advance(); // consume AS
                TypeRef castType = ParseTypeRef();
                auto cast = std::make_unique<CastExpr>();
                cast->location = asLoc;
                cast->targetType = std::move(castType);
                cast->inner = std::move(base);
                base = std::move(cast);
                continue;
            }

            break;
        }
        return base;
    }

    inline ExprPtr Parser::ParsePrimary() {
        Token t = Peek();
        if (Match(TokenKind::IntegerLiteral)) {
            auto e = std::make_unique<IntLiteralExpr>();
            e->location = t.location;
            // Preserve the full magnitude for type inference and the int64 bit
            // pattern for code generation.
            e->numericValue = t.numericValue;
            e->value = static_cast<int64_t>(t.intValue);
            e->numericSuffix = t.numericSuffix;
            e->rawText = t.text;
            return ParsePostfix(std::move(e));
        }
        if (Match(TokenKind::FloatLiteral)) {
            auto e = std::make_unique<FloatLiteralExpr>();
            e->location = t.location;
            e->value = t.numericValue;
            e->numericSuffix = t.numericSuffix;
            e->rawText = t.text;
            for (char ch : t.text) {
                char up = QBX::String::ToUpper(ch);
                if (up == 'E' || up == 'D' || up == 'F') {
                    e->exponentMarker = up;
                    break;
                }
            }
            return ParsePostfix(std::move(e));
        }
        if (Match(TokenKind::StringLiteral)) {
            auto e = std::make_unique<StringLiteralExpr>();
            e->location = t.location;
            e->value = t.text;
            return ParsePostfix(std::move(e));
        }
        // _CAST(type, expression) — explicit type cast.
        if (t.builtinId == BuiltinId::Cast) {
            Advance(); // consume _CAST
            SourceLocation loc = previous.location;
            Expect(TokenKind::LParen, "expected '(' after _CAST");
            TypeRef targetType = ParseTypeRef();
            if (targetType.kind == TypeRef::Kind::Unknown) {
                sink.Error("expected type in _CAST", Peek().location);
            }
            Expect(TokenKind::Comma, "expected ',' after _CAST type");
            ExprPtr inner = ParseExpr();
            Expect(TokenKind::RParen, "expected ')' after _CAST expression");
            auto cast = std::make_unique<CastExpr>();
            cast->location = loc;
            cast->targetType = std::move(targetType);
            cast->inner = std::move(inner);
            return ParsePostfix(std::move(cast));
        }
        // Don't consume binary operators (AND, OR, XOR, EQV, IMP, etc.) in primary position.
        // Let ParseExprPrec() handle operator precedence.
        if ((!IsBinaryOp(t.kind) || t.kind == TokenKind::Shl || t.kind == TokenKind::Shr || t.kind == TokenKind::Rol || t.kind == TokenKind::Ror) &&
            (IsNameToken(t) || t.IsExt() || t.kind == TokenKind::KwPen || (t.kind == TokenKind::KwPlay && t.builtinId != BuiltinId::None))) {
            Advance();
            auto v = std::make_unique<VariableExpr>();
            v->location = t.location;
            v->name = t.text;
            v->tokenKind = t.kind;
            v->builtinId = t.builtinId;
            return ParsePostfix(std::move(v));
        }
        if (Match(TokenKind::LParen)) {
            ExprPtr e = ParseExpr();
            if (e) {
                e->parenthesized = true;
            }
            Expect(TokenKind::RParen, "expected ')' after expression");
            return ParsePostfix(std::move(e));
        }
        if (Match(TokenKind::LBrace)) {
            auto list = std::make_unique<InitializerListExpr>();
            list->location = t.location;
            if (!Check(TokenKind::RBrace)) {
                do {
                    list->elements.push_back(ParseExpr());
                } while (Match(TokenKind::Comma));
            }
            Expect(TokenKind::RBrace, "expected '}' to close array initializer");
            return list;
        }

        sink.Error("expected expression", t.location);
        return nullptr;
    }

    inline ExprPtr Parser::ParseCallArgs(std::string name, SourceLocation loc) {
        auto call = std::make_unique<CallExpr>();
        call->location = std::move(loc);
        call->name = std::move(name);
        if (!Check(TokenKind::RParen)) {
            do {
                if (Check(TokenKind::Comma) || Check(TokenKind::RParen)) {
                    call->args.push_back(nullptr);
                } else {
                    Match(TokenKind::Hash);
                    call->args.push_back(ParseExpr());
                }
            } while (Match(TokenKind::Comma));
        }
        Expect(TokenKind::RParen, "expected ')' after function args");
        return call;
    }

    inline ExprPtr Parser::ParseLenArgs(const VariableExpr &var) {
        auto call = std::make_unique<CallExpr>();
        call->location = var.location;
        call->name = var.name;
        call->tokenKind = var.tokenKind;
        call->builtinId = var.builtinId;
        if (!Check(TokenKind::RParen)) {
            // LEN can be used like C++ sizeof with a type name:
            //   LEN(LONG), LEN(_UNSIGNED LONG), LEN(_BIT * 7)
            if (IsTypeStart(Peek())) {
                auto typeLit = std::make_unique<TypeLiteralExpr>();
                typeLit->location = Peek().location;
                typeLit->typeValue = ParseTypeRef();
                call->args.push_back(std::move(typeLit));
            } else {
                call->args.push_back(ParseExpr());
            }
        }
        Expect(TokenKind::RParen, "expected ')' after LEN arguments");
        return call;
    }

    inline ExprPtr Parser::ParseMemGetArgs(const VariableExpr &var) {
        auto call = std::make_unique<CallExpr>();
        call->location = var.location;
        call->name = var.name;
        call->tokenKind = var.tokenKind;
        call->builtinId = var.builtinId;
        if (!Check(TokenKind::RParen)) {
            // First argument: memory block expression
            call->args.push_back(ParseExpr());
            if (Match(TokenKind::Comma)) {
                // Second argument: offset expression
                call->args.push_back(ParseExpr());
                if (Match(TokenKind::Comma)) {
                    // Third argument: either a destination variable (statement form)
                    // or a type literal (return-value function form).
                    if (IsTypeStart(Peek())) {
                        auto typeLit = std::make_unique<TypeLiteralExpr>();
                        typeLit->location = Peek().location;
                        typeLit->typeValue = ParseTypeRef();
                        call->args.push_back(std::move(typeLit));
                    } else {
                        call->args.push_back(ParseExpr());
                    }
                }
            }
            while (Match(TokenKind::Comma)) {
                // _MEMGET does not take more than three arguments; consume extras to recover.
                (void)ParseExpr();
            }
        }
        Expect(TokenKind::RParen, "expected ')' after _MEMGET arguments");
        return call;
    }

    inline ExprPtr Parser::ParseMkArgs(const VariableExpr &var) {
        auto call = std::make_unique<CallExpr>();
        call->location = var.location;
        call->name = var.name;
        call->tokenKind = var.tokenKind;
        call->builtinId = var.builtinId;
        // _MK$(numericalType, numericalValue)
        if (IsTypeStart(Peek())) {
            auto typeLit = std::make_unique<TypeLiteralExpr>();
            typeLit->location = Peek().location;
            typeLit->typeValue = ParseTypeRef();
            call->args.push_back(std::move(typeLit));
        } else if (!Check(TokenKind::RParen)) {
            call->args.push_back(ParseExpr());
        }
        if (Match(TokenKind::Comma)) {
            call->args.push_back(ParseExpr());
        }
        Expect(TokenKind::RParen, "expected ')' after _MK$ arguments");
        return call;
    }

    inline ExprPtr Parser::ParseCvArgs(const VariableExpr &var) {
        auto call = std::make_unique<CallExpr>();
        call->location = var.location;
        call->name = var.name;
        call->tokenKind = var.tokenKind;
        call->builtinId = var.builtinId;
        // _CV(numericalType, MKstringValue$)
        if (IsTypeStart(Peek())) {
            auto typeLit = std::make_unique<TypeLiteralExpr>();
            typeLit->location = Peek().location;
            typeLit->typeValue = ParseTypeRef();
            call->args.push_back(std::move(typeLit));
        } else if (!Check(TokenKind::RParen)) {
            call->args.push_back(ParseExpr());
        }
        if (Match(TokenKind::Comma)) {
            call->args.push_back(ParseExpr());
        }
        Expect(TokenKind::RParen, "expected ')' after _CV arguments");
        return call;
    }

    inline ExprPtr Parser::ParseValArgs(const VariableExpr &var) {
        auto call = std::make_unique<CallExpr>();
        call->location = var.location;
        call->name = var.name;
        call->tokenKind = var.tokenKind;
        call->builtinId = var.builtinId;
        // VAL(stringValue$[, numericalType])
        if (!Check(TokenKind::RParen)) {
            call->args.push_back(ParseExpr());
        }
        if (Match(TokenKind::Comma)) {
            if (IsTypeStart(Peek())) {
                auto typeLit = std::make_unique<TypeLiteralExpr>();
                typeLit->location = Peek().location;
                typeLit->typeValue = ParseTypeRef();
                call->args.push_back(std::move(typeLit));
            } else {
                sink.Error("expected a numeric type as second argument to VAL", Peek().location);
            }
        }
        Expect(TokenKind::RParen, "expected ')' after VAL arguments");
        return call;
    }

    inline TypeRef Parser::ParseTypeRef() {
        TypeRef t;
        Token k = Peek();
        bool isUnsigned = Match(TokenKind::KwExtUnsigned);

        if (Match(TokenKind::KwInteger)) {
            t.kind = isUnsigned ? TypeRef::Kind::UnsignedInteger : TypeRef::Kind::Integer;
        } else if (Match(TokenKind::KwLong)) {
            t.kind = isUnsigned ? TypeRef::Kind::UnsignedLong : TypeRef::Kind::Long;
        } else if (Match(TokenKind::KwSingle)) {
            t.kind = TypeRef::Kind::Single;
        } else if (Match(TokenKind::KwDouble)) {
            t.kind = TypeRef::Kind::Double;
        } else if (Match(TokenKind::KwString)) {
            t.kind = TypeRef::Kind::String;
            if (Match(TokenKind::Star)) {
                t.kind = TypeRef::Kind::FixedString;
                if (Match(TokenKind::IntegerLiteral)) {
                    t.fixedLength = static_cast<uint32_t>(current.numericValue);
                } else if (IsNameToken(Peek())) {
                    t.fixedLengthName = Advance().text;
                } else {
                    sink.Error("Expected STRING * number/constant", Peek().location);
                }
            }
        } else if (Match(TokenKind::KwExtByte)) {
            t.kind = isUnsigned ? TypeRef::Kind::UnsignedByte : TypeRef::Kind::Byte;
        } else if (Match(TokenKind::KwExtInteger64)) {
            t.kind = isUnsigned ? TypeRef::Kind::UnsignedInteger64 : TypeRef::Kind::Integer64;
        } else if (Match(TokenKind::KwExtOffset)) {
            t.kind = isUnsigned ? TypeRef::Kind::UnsignedOffset : TypeRef::Kind::Offset;
        } else if (Match(TokenKind::KwExtFloat)) {
            t.kind = TypeRef::Kind::Float;
        } else if (Match(TokenKind::KwExtBit)) {
            t.kind = isUnsigned ? TypeRef::Kind::UnsignedBit : TypeRef::Kind::Bit;
            t.fixedLength = 1;
            if (Match(TokenKind::Star)) {
                t.fixedLength = 0;
                if (Match(TokenKind::IntegerLiteral)) {
                    t.fixedLength = static_cast<uint32_t>(current.numericValue);
                } else if (IsNameToken(Peek())) {
                    t.fixedLengthName = Advance().text;
                } else {
                    sink.Error("Expected _BIT * number", Peek().location);
                }
            }
        } else if (Match(TokenKind::KwExtMem)) {
            t.kind = TypeRef::Kind::Mem;
        } else if (Match(TokenKind::KwAny)) {
            t.kind = TypeRef::Kind::Any;
        } else {
            t.kind = TypeRef::Kind::UserType;
            t.userTypeName = k.text;
            Advance();
        }
        return t;
    }

    inline std::optional<TypeRef> Parser::ParseOptionalAs() {
        if (!Match(TokenKind::KwAs))
            return std::nullopt;
        return ParseTypeRef();
    }

    inline bool Parser::IsNameToken(const Token &token) const {
        if (token.kind == TokenKind::Identifier || token.kind == TokenKind::FunctionIdent || token.kind == TokenKind::KwExtBuiltin ||
            token.kind == TokenKind::Shl || token.kind == TokenKind::Shr || token.kind == TokenKind::Rol || token.kind == TokenKind::Ror) {
            return true;
        }
        if (!token.IsKeyword() && !token.IsExt()) {
            return false;
        }

        switch (token.kind) {
        case TokenKind::KwAnd:
        case TokenKind::KwAs:
        case TokenKind::KwByRef:
        case TokenKind::KwByVal:
        case TokenKind::KwCdecl:
        case TokenKind::KwConst:
        case TokenKind::KwEqv:
        case TokenKind::KwImp:
        case TokenKind::KwIs:
        case TokenKind::KwLocal:
        case TokenKind::KwMod:
        case TokenKind::KwNot:
        case TokenKind::KwOr:
        case TokenKind::KwStep:
        case TokenKind::KwThen:
        case TokenKind::KwElse:
        case TokenKind::KwTo:
        case TokenKind::KwUsing:
        case TokenKind::KwXor:
        case TokenKind::KwExtAndAlso:
        case TokenKind::KwExtOrElse:
        case TokenKind::KwExtDynamic:
        case TokenKind::KwExtStatic:
        case TokenKind::KwExtEnum:
            return false;
        default:
            return true;
        }
    }

    inline bool Parser::IsTypeStart(const Token &token) {
        if (token.kind == TokenKind::KwExtUnsigned) {
            Token t2 = Peek2();
            return t2.kind == TokenKind::KwInteger || t2.kind == TokenKind::KwLong || t2.kind == TokenKind::KwSingle || t2.kind == TokenKind::KwDouble ||
                   t2.kind == TokenKind::KwString || t2.kind == TokenKind::KwExtByte || t2.kind == TokenKind::KwExtInteger64 ||
                   t2.kind == TokenKind::KwExtOffset || t2.kind == TokenKind::KwExtFloat || t2.kind == TokenKind::KwExtBit || t2.kind == TokenKind::KwExtMem;
        }
        return token.kind == TokenKind::KwInteger || token.kind == TokenKind::KwLong || token.kind == TokenKind::KwSingle ||
               token.kind == TokenKind::KwDouble || token.kind == TokenKind::KwString || token.kind == TokenKind::KwExtByte ||
               token.kind == TokenKind::KwExtInteger64 || token.kind == TokenKind::KwExtOffset || token.kind == TokenKind::KwExtFloat ||
               token.kind == TokenKind::KwExtBit || token.kind == TokenKind::KwExtMem;
    }

    inline bool Parser::IsCastTypeFollowing() {
        if (!Check(TokenKind::KwAs))
            return false;
        Token typeTok = Peek2();
        if (typeTok.kind == TokenKind::KwExtUnsigned) {
            return IsTypeStart(Peek3());
        }
        return IsTypeStart(typeTok);
    }

    inline ParamDecl Parser::ParseOneParam() {
        ParamDecl p;
        {
            while (true) {
                Token modeTok = Peek();
                if (modeTok.kind == TokenKind::KwByVal) {
                    if (p.byVal || p.byRef) {
                        sink.Error("duplicate parameter passing mode", modeTok.location);
                    } else {
                        p.byVal = true;
                    }
                    Advance();
                } else if (modeTok.kind == TokenKind::KwByRef) {
                    if (p.byVal || p.byRef) {
                        sink.Error("duplicate parameter passing mode", modeTok.location);
                    } else {
                        p.byRef = true;
                    }
                    Advance();
                } else if (modeTok.kind == TokenKind::KwConst) {
                    if (p.isConst) {
                        sink.Error("duplicate CONST modifier", modeTok.location);
                    } else {
                        p.isConst = true;
                    }
                    Advance();
                } else {
                    break;
                }
            }
        }

        bool isNonParamToken = !IsNameToken(Peek()) || Check(TokenKind::LParen) || Check(TokenKind::RParen) || Check(TokenKind::Comma) ||
                               Check(TokenKind::KwAs) || Check(TokenKind::KwByRef) || Check(TokenKind::KwByVal) || Check(TokenKind::KwConst) ||
                               Check(TokenKind::Eq) || Check(TokenKind::KwTo) || Check(TokenKind::Eof) || Check(TokenKind::Newline) ||
                               Check(TokenKind::Colon) || Check(TokenKind::Semicolon) || Check(TokenKind::Hash);
        if (!isNonParamToken) {
            p.name = Advance().text;
        } else {
            p.name = Expect(TokenKind::Identifier, "expected parameter name").text;
        }

        if (Match(TokenKind::LParen)) {
            p.isArray = true;
            int32_t commaCount = 0;
            while (Check(TokenKind::Comma)) {
                Advance();
                ++commaCount;
            }
            // a() with no commas leaves the dimension count open; a(,) or a(,,)
            // explicitly declare 2 or 3 dimensions and will be checked strictly.
            p.arrayDimensions = commaCount > 0 ? commaCount + 1 : 0;
            Expect(TokenKind::RParen, "expected ')' in parameter array declarator");
        }

        std::optional<TypeRef> t = ParseOptionalAs();
        if (t.has_value()) {
            p.type = t.value();
        } else if (std::shared_ptr<TypeRef> suffixType = TypeRefFromSuffix(p.name)) {
            p.type = *suffixType;
        } else {
            p.type = TypeRef{}; // Unknown: resolve from DEF* table during semantic analysis
        }

        if (Match(TokenKind::Eq)) {
            p.defaultValue = ParseExpr();
        }

        return p;
    }

    inline std::vector<ParamDecl> Parser::ParseParamList() {
        std::vector<ParamDecl> params;
        if (Check(TokenKind::RParen))
            return params;
        do {
            params.push_back(ParseOneParam());
        } while (Match(TokenKind::Comma));
        return params;
    }

    inline std::string Parser::ParseDottedName(const Token &first) {
        std::string name = first.text;
        while (true) {
            Token next = Peek();
            if (next.kind == TokenKind::Dot) {
                name += Advance().text; // '.'
                Token member = Peek();
                if (IsNameToken(member) || member.kind == TokenKind::IntegerLiteral || member.kind == TokenKind::FloatLiteral) {
                    name += Advance().text;
                } else {
                    sink.Error("expected identifier after '.' in name", member.location);
                    break;
                }
            } else if (next.kind == TokenKind::FloatLiteral && !next.text.empty() && next.text[0] == '.') {
                name += Advance().text;
                if (IsNameToken(Peek())) {
                    name += Advance().text;
                }
            } else {
                break;
            }
        }
        return name;
    }

    inline int Parser::OperatorPrecedence(TokenKind op) const {
        switch (op) {
        case TokenKind::Caret:
            return static_cast<int>(Precedence::Power);
        case TokenKind::Star:
        case TokenKind::Slash:
            return static_cast<int>(Precedence::Multiplicative);
        case TokenKind::Backslash:
            return static_cast<int>(Precedence::IntegerDivide);
        case TokenKind::KwMod:
            return static_cast<int>(Precedence::Mod);
        case TokenKind::Plus:
        case TokenKind::Minus:
            return static_cast<int>(Precedence::Additive);
        case TokenKind::Shl:
        case TokenKind::Shr:
        case TokenKind::Rol:
        case TokenKind::Ror:
            return static_cast<int>(Precedence::Shift);
        case TokenKind::Eq:
        case TokenKind::NotEq:
        case TokenKind::Lt:
        case TokenKind::LtEq:
        case TokenKind::Gt:
        case TokenKind::GtEq:
            return static_cast<int>(Precedence::Relational);
        case TokenKind::KwAnd:
            return static_cast<int>(Precedence::And);
        case TokenKind::KwOr:
            return static_cast<int>(Precedence::Or);
        case TokenKind::KwXor:
            return static_cast<int>(Precedence::Xor);
        case TokenKind::KwEqv:
            return static_cast<int>(Precedence::Eqv);
        case TokenKind::KwImp:
            return static_cast<int>(Precedence::Imp);
        case TokenKind::KwExtAndAlso:
            return static_cast<int>(Precedence::AndAlso);
        case TokenKind::KwExtOrElse:
            return static_cast<int>(Precedence::OrElse);
        default:
            return 0;
        }
    }

    inline bool Parser::IsBinaryOp(TokenKind op) const {
        return OperatorPrecedence(op) > 0;
    }

} // namespace QBC
