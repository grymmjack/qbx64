// QBX64 Compiler
// Copyright (c) 2026, QB64 Phoenix Edition Team

#pragma once

// Type system — canonical type representations used by all compiler stages.
//
// Design notes:
//  - Types are interned: identical type descriptions share the same TypeInfo
//    object. Use TypeSystem::Intern() to obtain a TypeRef.
//  - Maps directly onto QB64-PE's type model (see og/qb64pe source and
//    qbc/src/types.hh for reference) while using our naming conventions.
//  - TypeRef (defined in ast.hpp) is the lightweight handle. TypeInfo is the
//    full backing record; callers rarely need the full record.

#include "ast.hpp"
#include "keywords.hpp"
#include <array>
#include <cctype>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace QBC {

    // ── Canonical type singletons ─────────────────────────────────────────────────

    // Obtain well-known type references directly. These are constructed once at
    // TypeSystem::Init() and returned cheaply thereafter.
    namespace BuiltinType {
        inline std::shared_ptr<TypeRef> Integer();      // 16-bit INTEGER
        inline std::shared_ptr<TypeRef> Long();         // 32-bit LONG
        inline std::shared_ptr<TypeRef> Integer64();    // 64-bit _INTEGER64
        inline std::shared_ptr<TypeRef> Single();       // 32-bit SINGLE
        inline std::shared_ptr<TypeRef> Double();       // 64-bit DOUBLE
        inline std::shared_ptr<TypeRef> Float();        // 80-bit _FLOAT
        inline std::shared_ptr<TypeRef> String();       // variable-length STRING
        inline std::shared_ptr<TypeRef> Byte();         // _BYTE
        inline std::shared_ptr<TypeRef> UnsignedByte(); // _UNSIGNED _BYTE
        inline std::shared_ptr<TypeRef> UnsignedInt();
        inline std::shared_ptr<TypeRef> UnsignedLong();
        inline std::shared_ptr<TypeRef> UnsignedInt64();
        inline std::shared_ptr<TypeRef> Offset();      // _OFFSET
        inline std::shared_ptr<TypeRef> UnsignedOff(); // _UNSIGNED _OFFSET
        inline std::shared_ptr<TypeRef> Bit();         // _BIT
        inline std::shared_ptr<TypeRef> UnsignedBit(); // _UNSIGNED _BIT
        inline std::shared_ptr<TypeRef> Any();         // ANY (in procedure declarations)
    } // namespace BuiltinType

    // ── Default type resolution (DEF INT / DEF SNG / etc.) ────────────────────────

    // A DefaultTypeTable maps the 26 letters A-Z to a default type.
    // Initialised to SINGLE for all letters (QB64-PE default).
    // Modified by DEFINT, DEFLNG, DEFDBL, DEFSNG, DEFSTR statements.
    struct DefaultTypeTable {
        std::shared_ptr<TypeRef> table[26];

        DefaultTypeTable();

        // Returns the default type for an identifier starting with 'letter' (A-Z).
        [[nodiscard]] std::shared_ptr<TypeRef> For(char letter) const;
        void SetRange(char first, char last, std::shared_ptr<TypeRef> type);
    };

    // ── User-defined type registry ────────────────────────────────────────────────

    struct UserTypeField {
        std::string name;
        std::shared_ptr<TypeRef> type;
        uint32_t offset = 0; // Byte offset within the struct
    };

    struct UserTypeInfo {
        std::string name;
        std::vector<UserTypeField> fields;
        uint32_t size = 0; // Total size in bytes (computed)
        TypePacking packing = TypePacking::Default;

        [[nodiscard]] const UserTypeField *FindField(std::string_view fname) const;
        [[nodiscard]] const UserTypeField *FindFieldExact(std::string_view fname) const;
    };

    struct EnumMemberInfo {
        std::string name;
        int64_t value = 0;
        uint64_t uintValue = 0;
        bool isUnsigned = false;
        SourceLocation location;
    };

    struct EnumInfo {
        std::string name;
        std::shared_ptr<TypeRef> underlyingType;
        std::vector<EnumMemberInfo> members;
        SourceLocation location;

        [[nodiscard]] const EnumMemberInfo *FindMember(std::string_view fname) const {
            std::string upper = QBX::String::ToUpper(fname);
            for (const auto &m : members) {
                if (QBX::String::ToUpper(m.name) == upper) {
                    return &m;
                }
            }
            return nullptr;
        }
    };

    // ── TypeSystem ────────────────────────────────────────────────────────────────

    // Forward declarations for helpers defined later in this header.
    [[nodiscard]] std::shared_ptr<TypeRef> TypeRefFromSuffix(std::string_view name);

    // Central registry for all types encountered/declared in the program.
    // Created once per compilation; passed by reference to all stages.
    class TypeSystem {
      public:
        TypeSystem();

        // Intern a TypeRef, returning a shared_ptr to the canonical copy.
        std::shared_ptr<TypeRef> Intern(const TypeRef &ref);

        // Register a user-defined TYPE.
        void RegisterUserType(UserTypeInfo info);

        // Look up a user-defined TYPE by name (upper-cased).
        [[nodiscard]] const UserTypeInfo *FindUserType(std::string_view name) const;

        // Register an enum definition.
        void RegisterEnum(EnumInfo info);

        // Look up an enum by name (upper-cased).
        [[nodiscard]] const EnumInfo *FindEnum(std::string_view name) const;

        // Convenience: build an array TypeRef wrapping an element TypeRef.
        std::shared_ptr<TypeRef> MakeArray(std::shared_ptr<TypeRef> elemType, std::vector<TypeRef::Dimension> dims, bool dynamicArray = false);

        // Infer the type of a literal token value.
        [[nodiscard]] std::shared_ptr<TypeRef> TypeOfLiteral(const Token &tok) const;

        // Determine the result type of a binary operation, or nullptr if invalid.
        [[nodiscard]] std::shared_ptr<TypeRef> BinaryResultType(const TypeRef &left, TokenKind op, const TypeRef &right) const;

        // Determine the result type of a unary operation, or nullptr if invalid.
        [[nodiscard]] std::shared_ptr<TypeRef> UnaryResultType(TokenKind op, const TypeRef &operand) const;

        // Is an implicit conversion from 'from' to 'to' allowed?
        [[nodiscard]] bool IsConvertible(const TypeRef &from, const TypeRef &to) const;

        // Numeric rank: used for implicit widening in mixed-mode arithmetic.
        [[nodiscard]] int NumericRank(const TypeRef &type) const;

        // True if the type is or contains an array or a variable-length STRING
        // (recursively for user-defined types).
        [[nodiscard]] bool ContainsArrayOrDynamicString(const TypeRef &type) const;

      private:
        std::unordered_map<std::string, UserTypeInfo> userTypes;
        std::unordered_map<std::string, EnumInfo> enums;
        std::vector<std::shared_ptr<TypeRef>> interned;

        [[nodiscard]] std::string TypeKey(const TypeRef &ref) const;
    };

} // namespace QBC

namespace QBC {

    inline bool TypeRef::IsNumeric() const {
        switch (kind) {
        case Kind::Integer:
        case Kind::Long:
        case Kind::Integer64:
        case Kind::Single:
        case Kind::Double:
        case Kind::Float:
        case Kind::Byte:
        case Kind::UnsignedByte:
        case Kind::UnsignedInteger:
        case Kind::UnsignedLong:
        case Kind::UnsignedInteger64:
        case Kind::Offset:
        case Kind::UnsignedOffset:
        case Kind::Bit:
        case Kind::UnsignedBit:
        case Kind::Enum:
            return true;
        default:
            return false;
        }
    }

    inline bool TypeRef::IsString() const {
        return kind == Kind::String || kind == Kind::FixedString;
    }

    inline bool TypeRef::IsFloatingPoint() const {
        return kind == Kind::Single || kind == Kind::Double || kind == Kind::Float;
    }

    inline bool TypeRef::IsInteger() const {
        switch (kind) {
        case Kind::Integer:
        case Kind::Long:
        case Kind::Integer64:
        case Kind::Byte:
        case Kind::UnsignedByte:
        case Kind::UnsignedInteger:
        case Kind::UnsignedLong:
        case Kind::UnsignedInteger64:
        case Kind::Offset:
        case Kind::UnsignedOffset:
        case Kind::Bit:
        case Kind::UnsignedBit:
        case Kind::Enum:
            return true;
        default:
            return false;
        }
    }

    inline bool TypeRef::IsUnsigned() const {
        if (kind == Kind::Enum && elementType) {
            return elementType->IsUnsigned();
        }
        switch (kind) {
        case Kind::UnsignedByte:
        case Kind::UnsignedInteger:
        case Kind::UnsignedLong:
        case Kind::UnsignedInteger64:
        case Kind::UnsignedOffset:
        case Kind::UnsignedBit:
            return true;
        default:
            return false;
        }
    }

    inline std::string TypeRef::CppTypeName() const {
        switch (kind) {
        case Kind::Integer:
            return "int16_t";
        case Kind::Long:
            return "int32_t";
        case Kind::Integer64:
            return "int64_t";
        case Kind::Single:
            return "float";
        case Kind::Double:
            return "double";
        case Kind::Float:
            return "long double";
        case Kind::String:
            return "QBX::DString";
        case Kind::FixedString:
            return "QBX::FString<" + std::to_string(fixedLength > 0 ? fixedLength : 1) + ">";
        case Kind::Byte:
            return "int8_t";
        case Kind::UnsignedByte:
            return "uint8_t";
        case Kind::UnsignedInteger:
            return "uint16_t";
        case Kind::UnsignedLong:
            return "uint32_t";
        case Kind::UnsignedInteger64:
            return "uint64_t";
        case Kind::Offset:
            return "intptr_t";
        case Kind::UnsignedOffset:
            return "uintptr_t";
        case Kind::Bit:
            return "QBX::SBit<" + std::to_string(fixedLength > 0 ? fixedLength : 1) + ">";
        case Kind::UnsignedBit:
            return "QBX::UBit<" + std::to_string(fixedLength > 0 ? fixedLength : 1) + ">";
        case Kind::Mem:
            return "QBX::type_mem_block";
        case Kind::UserType: {
            return "TYPE_" + QBX::String::ToUpperIdentifier(userTypeName);
        }
        case Kind::Enum: {
            if (elementType) {
                return elementType->CppTypeName();
            }
            return "int32_t";
        }
        case Kind::Array: {
            if (!elementType) {
                return "QBX::DArray<int32_t>";
            }

            if (!IsFixedArray()) {
                // Dynamic array: owned container with per-dimension bounds.
                return "QBX::DArray<" + elementType->CppTypeName() + ">";
            }

            // Fixed-size array: build nested std::array.
            // 1D fixed arrays with lower > 0 retain an extra [0] slot for QB64 compatibility,
            // while multi-dimensional fixed arrays remain tightly packed to exact logical bounds.
            std::string result = elementType->CppTypeName();
            for (int i = static_cast<int>(dimensions.size()) - 1; i >= 0; --i) {
                int64_t size = dimensions[i].upper - dimensions[i].lower + 1;
                if (dimensions.size() == 1 && dimensions[0].lower > 0) {
                    size += 1;
                }
                if (size <= 0) {
                    size = 0; // Safety: handle invalid bounds
                }
                result = "std::array<" + result + ", " + std::to_string(size) + ">";
            }
            return result;
        }
        case Kind::Any:
            return "void*";
        default:
            return "int32_t";
        }
    }

    inline std::string TypeRef::TypeName() const {
        switch (kind) {
        case Kind::Unknown:
            return KeywordName(TokenKind::KwInteger);
        case Kind::Integer:
            return KeywordName(TokenKind::KwInteger);
        case Kind::Long:
            return KeywordName(TokenKind::KwLong);
        case Kind::Integer64:
            return KeywordName(TokenKind::KwExtInteger64);
        case Kind::Single:
            return KeywordName(TokenKind::KwSingle);
        case Kind::Double:
            return KeywordName(TokenKind::KwDouble);
        case Kind::Float:
            return KeywordName(TokenKind::KwExtFloat);
        case Kind::String:
            return KeywordName(TokenKind::KwString);
        case Kind::FixedString:
            return KeywordName(TokenKind::KwString);
        case Kind::Byte:
            return KeywordName(TokenKind::KwExtByte);
        case Kind::UnsignedByte:
            return "_UNSIGNED _BYTE";
        case Kind::UnsignedInteger:
            return "_UNSIGNED INTEGER";
        case Kind::UnsignedLong:
            return "_UNSIGNED LONG";
        case Kind::UnsignedInteger64:
            return "_UNSIGNED _INTEGER64";
        case Kind::Offset:
            return KeywordName(TokenKind::KwExtOffset);
        case Kind::UnsignedOffset:
            return "_UNSIGNED _OFFSET";
        case Kind::Bit:
            return KeywordName(TokenKind::KwExtBit);
        case Kind::UnsignedBit:
            return "_UNSIGNED _BIT";
        case Kind::Mem:
            return KeywordName(TokenKind::KwExtMem);
        case Kind::UserType:
            return userTypeName;
        case Kind::Enum:
            return userTypeName.empty() ? "ENUM" : userTypeName;
        case Kind::Array:
            return "ARRAY";
        case Kind::Any:
            return KeywordName(TokenKind::KwAny);
        }
        return KeywordName(TokenKind::KwInteger);
    }

    namespace BuiltinType {
        inline std::shared_ptr<TypeRef> MakeBuiltin(TypeRef::Kind kind) {
            auto type = std::make_shared<TypeRef>();
            type->kind = kind;
            return type;
        }

        inline std::shared_ptr<TypeRef> Integer() {
            static std::shared_ptr<TypeRef> type = MakeBuiltin(TypeRef::Kind::Integer);
            return type;
        }

        inline std::shared_ptr<TypeRef> Long() {
            static std::shared_ptr<TypeRef> type = MakeBuiltin(TypeRef::Kind::Long);
            return type;
        }

        inline std::shared_ptr<TypeRef> Integer64() {
            static std::shared_ptr<TypeRef> type = MakeBuiltin(TypeRef::Kind::Integer64);
            return type;
        }

        inline std::shared_ptr<TypeRef> Single() {
            static std::shared_ptr<TypeRef> type = MakeBuiltin(TypeRef::Kind::Single);
            return type;
        }

        inline std::shared_ptr<TypeRef> Double() {
            static std::shared_ptr<TypeRef> type = MakeBuiltin(TypeRef::Kind::Double);
            return type;
        }

        inline std::shared_ptr<TypeRef> Float() {
            static std::shared_ptr<TypeRef> type = MakeBuiltin(TypeRef::Kind::Float);
            return type;
        }

        inline std::shared_ptr<TypeRef> String() {
            static std::shared_ptr<TypeRef> type = MakeBuiltin(TypeRef::Kind::String);
            return type;
        }

        inline std::shared_ptr<TypeRef> Byte() {
            static std::shared_ptr<TypeRef> type = MakeBuiltin(TypeRef::Kind::Byte);
            return type;
        }

        inline std::shared_ptr<TypeRef> UnsignedByte() {
            static std::shared_ptr<TypeRef> type = MakeBuiltin(TypeRef::Kind::UnsignedByte);
            return type;
        }

        inline std::shared_ptr<TypeRef> UnsignedInt() {
            static std::shared_ptr<TypeRef> type = MakeBuiltin(TypeRef::Kind::UnsignedInteger);
            return type;
        }

        inline std::shared_ptr<TypeRef> UnsignedLong() {
            static std::shared_ptr<TypeRef> type = MakeBuiltin(TypeRef::Kind::UnsignedLong);
            return type;
        }

        inline std::shared_ptr<TypeRef> UnsignedInt64() {
            static std::shared_ptr<TypeRef> type = MakeBuiltin(TypeRef::Kind::UnsignedInteger64);
            return type;
        }

        inline std::shared_ptr<TypeRef> Offset() {
            static std::shared_ptr<TypeRef> type = MakeBuiltin(TypeRef::Kind::Offset);
            return type;
        }

        inline std::shared_ptr<TypeRef> UnsignedOff() {
            static std::shared_ptr<TypeRef> type = MakeBuiltin(TypeRef::Kind::UnsignedOffset);
            return type;
        }

        inline std::shared_ptr<TypeRef> Bit() {
            static std::shared_ptr<TypeRef> type = []() {
                auto t = MakeBuiltin(TypeRef::Kind::Bit);
                t->fixedLength = 1;
                return t;
            }();
            return type;
        }

        inline std::shared_ptr<TypeRef> UnsignedBit() {
            static std::shared_ptr<TypeRef> type = []() {
                auto t = MakeBuiltin(TypeRef::Kind::UnsignedBit);
                t->fixedLength = 1;
                return t;
            }();
            return type;
        }

        inline std::shared_ptr<TypeRef> Any() {
            static std::shared_ptr<TypeRef> type = MakeBuiltin(TypeRef::Kind::Any);
            return type;
        }
    } // namespace BuiltinType

    inline DefaultTypeTable::DefaultTypeTable() {
        for (std::shared_ptr<TypeRef> &type : table) {
            type = BuiltinType::Single();
        }
    }

    inline std::shared_ptr<TypeRef> DefaultTypeTable::For(char letter) const {
        if (letter >= 'a' && letter <= 'z') {
            letter = static_cast<char>(letter - 'a' + 'A');
        }
        if (letter < 'A' || letter > 'Z') {
            return BuiltinType::Single();
        }
        return table[letter - 'A'];
    }

    inline void DefaultTypeTable::SetRange(char first, char last, std::shared_ptr<TypeRef> type) {
        if (!type) {
            return;
        }
        if (first > last) {
            std::swap(first, last);
        }
        for (char c = first; c <= last; ++c) {
            if (c >= 'A' && c <= 'Z') {
                table[c - 'A'] = type;
            }
        }
    }


    inline TypeSystem::TypeSystem() = default;

    inline std::string TypeSystem::TypeKey(const TypeRef &ref) const {
        std::string key = std::to_string(static_cast<int32_t>(ref.kind));
        key += ":" + ref.userTypeName;
        key += ":" + std::to_string(ref.fixedLength);
        if (ref.elementType) {
            key += ":elem=" + TypeKey(*ref.elementType);
        }
        key += ref.dynamicArray ? ":dynamic=1" : ":dynamic=0";
        for (const TypeRef::Dimension &dim : ref.dimensions) {
            key += ":" + std::to_string(dim.lower) + ":" + std::to_string(dim.upper);
        }
        return key;
    }

    inline std::shared_ptr<TypeRef> TypeSystem::Intern(const TypeRef &ref) {
        std::string key = TypeKey(ref);
        for (const std::shared_ptr<TypeRef> &candidate : interned) {
            if (TypeKey(*candidate) == key) {
                return candidate;
            }
        }
        auto stored = std::make_shared<TypeRef>(ref);
        interned.push_back(stored);
        return stored;
    }

    inline void TypeSystem::RegisterUserType(UserTypeInfo info) {
        userTypes[info.name] = std::move(info);
    }

    inline const UserTypeInfo *TypeSystem::FindUserType(std::string_view name) const {
        auto it = userTypes.find(std::string(name));
        return it == userTypes.end() ? nullptr : &it->second;
    }

    inline void TypeSystem::RegisterEnum(EnumInfo info) {
        std::string upper = QBX::String::ToUpper(info.name);
        enums[upper] = std::move(info);
    }

    inline const EnumInfo *TypeSystem::FindEnum(std::string_view name) const {
        std::string upper = QBX::String::ToUpper(name);
        auto it = enums.find(upper);
        return it == enums.end() ? nullptr : &it->second;
    }

    inline std::shared_ptr<TypeRef> TypeSystem::MakeArray(std::shared_ptr<TypeRef> elemType, std::vector<TypeRef::Dimension> dims, bool dynamicArray) {
        TypeRef ref;
        ref.kind = TypeRef::Kind::Array;
        ref.elementType = std::move(elemType);
        ref.dimensions = std::move(dims);
        ref.dynamicArray = dynamicArray;
        return Intern(ref);
    }

    inline std::shared_ptr<TypeRef> TypeSystem::TypeOfLiteral(const Token &tok) const {
        switch (tok.kind) {
        case TokenKind::IntegerLiteral: {
            const long double v = tok.numericValue;
            constexpr long double int16Min = static_cast<long double>(std::numeric_limits<int16_t>::min());
            constexpr long double int16Max = static_cast<long double>(std::numeric_limits<int16_t>::max());
            constexpr long double int32Min = static_cast<long double>(std::numeric_limits<int32_t>::min());
            constexpr long double int32Max = static_cast<long double>(std::numeric_limits<int32_t>::max());
            constexpr long double int64Min = static_cast<long double>(std::numeric_limits<int64_t>::min());
            constexpr long double int64Max = static_cast<long double>(std::numeric_limits<int64_t>::max());
            constexpr long double uint64Max = static_cast<long double>(std::numeric_limits<uint64_t>::max());
            if (v >= int16Min && v <= int16Max) {
                return BuiltinType::Integer();
            }
            if (v >= int32Min && v <= int32Max) {
                return BuiltinType::Long();
            }
            if (v >= int64Min && v <= int64Max) {
                return BuiltinType::Integer64();
            }
            if (v >= 0.0L && v <= uint64Max) {
                return BuiltinType::UnsignedInt64();
            }
            return BuiltinType::Integer64();
        }
        case TokenKind::FloatLiteral: {
            if (!tok.numericSuffix.empty()) {
                const std::string decorated = std::string("_") + std::string(tok.numericSuffix);
                if (std::shared_ptr<TypeRef> suffixType = TypeRefFromSuffix(decorated)) {
                    if (suffixType->IsFloatingPoint()) {
                        return suffixType;
                    }
                }
            }
            bool hasD = false;
            bool hasEF = false;
            for (char ch : tok.text) {
                const char up = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
                if (up == 'D') {
                    hasD = true;
                } else if (up == 'E' || up == 'F') {
                    hasEF = true;
                }
            }
            if (hasD) {
                return BuiltinType::Double();
            }
            if (hasEF) {
                return BuiltinType::Single();
            }
            // No exponent: infer from significant digits.
            bool started = false;
            int32_t sigDigits = 0;
            for (char ch : tok.text) {
                if (ch == '.' || ch == '+' || ch == '-') {
                    continue;
                }
                if (std::isdigit(static_cast<unsigned char>(ch))) {
                    if (ch != '0' || started) {
                        started = true;
                        ++sigDigits;
                    }
                } else {
                    break; // suffix
                }
            }
            return sigDigits <= 7 ? BuiltinType::Single() : BuiltinType::Double();
        }
        case TokenKind::StringLiteral:
            return BuiltinType::String();
        default:
            return BuiltinType::Single();
        }
    }

    inline int TypeSystem::NumericRank(const TypeRef &type) const {
        if (type.kind == TypeRef::Kind::Enum && type.elementType) {
            return NumericRank(*type.elementType);
        }
        switch (type.kind) {
        case TypeRef::Kind::Byte:
        case TypeRef::Kind::UnsignedByte:
        case TypeRef::Kind::Bit:
            return 1;
        case TypeRef::Kind::Integer:
        case TypeRef::Kind::UnsignedInteger:
            return 2;
        case TypeRef::Kind::Long:
        case TypeRef::Kind::UnsignedLong:
        case TypeRef::Kind::Enum:
            return 3;
        case TypeRef::Kind::Integer64:
        case TypeRef::Kind::UnsignedInteger64:
        case TypeRef::Kind::Offset:
        case TypeRef::Kind::UnsignedOffset:
            return 4;

        case TypeRef::Kind::Single:
            return 5;
        case TypeRef::Kind::Double:
            return 6;
        case TypeRef::Kind::Float:
            return 7;
        default:
            return 0;
        }
    }

    inline bool TypeSystem::ContainsArrayOrDynamicString(const TypeRef &type) const {
        if (type.IsArray()) {
            return true;
        }
        if (type.kind == TypeRef::Kind::String) {
            return true;
        }
        if (type.kind == TypeRef::Kind::UserType && !type.userTypeName.empty()) {
            if (const UserTypeInfo *ut = FindUserType(type.userTypeName)) {
                for (const UserTypeField &field : ut->fields) {
                    if (field.type && ContainsArrayOrDynamicString(*field.type)) {
                        return true;
                    }
                }
            }
        }
        return false;
    }

    inline std::shared_ptr<TypeRef> TypeSystem::BinaryResultType(const TypeRef &left, TokenKind op, const TypeRef &right) const {
        // Relational operators and short-circuit logical operators produce a QB boolean
        // (LONG, stored as int32_t by ToQBBool).
        if (op == TokenKind::Eq || op == TokenKind::NotEq || op == TokenKind::Lt || op == TokenKind::LtEq || op == TokenKind::Gt || op == TokenKind::GtEq ||
            op == TokenKind::KwExtAndAlso || op == TokenKind::KwExtOrElse) {
            if (left.IsString() && right.IsString()) {
                return BuiltinType::Long();
            }
            if (!left.IsNumeric() || !right.IsNumeric()) {
                return nullptr;
            }
            return BuiltinType::Long();
        }

        if (left.IsString() || right.IsString()) {
            if (left.IsString() && right.IsString()) {
                return BuiltinType::String();
            }
            return nullptr;
        }
        if (!left.IsNumeric() || !right.IsNumeric()) {
            return nullptr;
        }

        // Bitwise operators always produce an integer result, treating floats as LONG.
        if (op == TokenKind::KwAnd || op == TokenKind::KwOr || op == TokenKind::KwXor || op == TokenKind::KwEqv || op == TokenKind::KwImp ||
            op == TokenKind::Shl || op == TokenKind::Shr || op == TokenKind::Rol || op == TokenKind::Ror) {
            bool hasUnsigned64 = left.kind == TypeRef::Kind::UnsignedInteger64 || left.kind == TypeRef::Kind::UnsignedOffset ||
                                 right.kind == TypeRef::Kind::UnsignedInteger64 || right.kind == TypeRef::Kind::UnsignedOffset;
            bool hasSigned64 = left.kind == TypeRef::Kind::Integer64 || left.kind == TypeRef::Kind::Offset || right.kind == TypeRef::Kind::Integer64 ||
                               right.kind == TypeRef::Kind::Offset;
            if (hasUnsigned64) {
                return BuiltinType::UnsignedInt64();
            }
            if (hasSigned64) {
                return BuiltinType::Integer64();
            }
            return BuiltinType::Long();
        }

        auto resultType = NumericRank(left) >= NumericRank(right) ? std::make_shared<TypeRef>(left) : std::make_shared<TypeRef>(right);
        // QB64 float-division and exponentiation always produce at least SINGLE
        // even when both operands are integers.
        if ((op == TokenKind::Slash || op == TokenKind::Caret) && NumericRank(*resultType) < NumericRank(*BuiltinType::Single())) {
            return BuiltinType::Single();
        }
        return resultType;
    }

    inline std::shared_ptr<TypeRef> TypeSystem::UnaryResultType(TokenKind op, const TypeRef &operand) const {
        if (!operand.IsNumeric()) {
            return nullptr;
        }
        // Bitwise NOT always produces an integer result, treating floats as LONG.
        if (op == TokenKind::KwNot) {
            if (operand.kind == TypeRef::Kind::UnsignedInteger64 || operand.kind == TypeRef::Kind::UnsignedOffset) {
                return BuiltinType::UnsignedInt64();
            }
            if (operand.kind == TypeRef::Kind::Integer64 || operand.kind == TypeRef::Kind::Offset) {
                return BuiltinType::Integer64();
            }
            return BuiltinType::Long();
        }
        return std::make_shared<TypeRef>(operand);
    }

    inline bool TypeSystem::IsConvertible(const TypeRef &from, const TypeRef &to) const {
        if (from.kind == TypeRef::Kind::Unknown || to.kind == TypeRef::Kind::Unknown) {
            return false;
        }
        if (from.kind == to.kind) {
            if (from.kind == TypeRef::Kind::UserType) {
                return QBX::String::ToUpperIdentifier(from.userTypeName) == QBX::String::ToUpperIdentifier(to.userTypeName);
            }
            if (from.kind == TypeRef::Kind::Array) {
                return false;
            }
            return true;
        }
        if (from.IsNumeric() && to.IsNumeric()) {
            return true;
        }
        if (from.IsString() && to.IsString()) {
            return true;
        }
        return false;
    }

    // ── QB64 type-suffix tables and utilities ─────────────────────────────────────
    //
    // QB64 type-suffix reference (longest-first, must be matched in that order):
    //
    //   ~%&   _UNSIGNED _OFFSET
    //   ~&&   _UNSIGNED _INTEGER64   (64-bit unsigned)
    //   ~%%   _UNSIGNED _BYTE        (8-bit unsigned)
    //   ~&    _UNSIGNED LONG         (32-bit unsigned)
    //   ~%    _UNSIGNED INTEGER      (16-bit unsigned)
    //   ~`    _UNSIGNED _BIT
    //   %&    _OFFSET
    //   &&    _INTEGER64             (64-bit signed)
    //   %%    _BYTE                  (8-bit signed)
    //   ##    _FLOAT                 (80-bit extended)
    //   $     STRING
    //   !     SINGLE                 (32-bit float)
    //   #     DOUBLE                 (64-bit float)
    //   &     LONG                   (32-bit signed)
    //   %     INTEGER                (16-bit signed)
    //   `     _BIT

    // Strip order: longest-first so multi-char suffixes are matched before their
    // single-char prefixes.  Use when removing a type suffix from an identifier.
    inline constexpr std::array<std::string_view, 16> kQbTypeSuffixes = {"~%&", "~&&", "~%%", "~&", "~%", "~`", "%&", "&&",
                                                                         "%%",  "##",  "$",   "!",  "#",  "&",  "%",  "`"};

    // Lookup order: used when retrying symbol lookup by appending each suffix in
    // turn to a stripped base name.
    inline constexpr std::array<std::string_view, 16> kQbLookupSuffixes = {"`",  "~`",  "%%", "~%%", "%", "~%", "%&", "~%&",
                                                                           "&&", "~&&", "&",  "~&",  "!", "##", "#",  "$"};

    [[nodiscard]] inline bool ParseSuffixLength(std::string_view text, uint32_t &value) noexcept {
        if (text.empty()) {
            return false;
        }
        uint64_t accum = 0;
        for (char ch : text) {
            if (!QBX::String::IsDecimalDigit(ch)) {
                return false;
            }
            accum = accum * 10 + static_cast<uint64_t>(ch - '0');
            if (accum > static_cast<uint64_t>(UINT32_MAX)) {
                return false;
            }
        }
        value = static_cast<uint32_t>(accum);
        return true;
    }

    [[nodiscard]] inline bool ParseBitLengthSuffix(std::string_view name, std::size_t &suffixStart, bool &isUnsigned, uint32_t &bitLength) noexcept {
        std::size_t tickPos = name.rfind('`');
        if (tickPos == std::string_view::npos || tickPos + 1 >= name.size()) {
            return false;
        }
        if (!ParseSuffixLength(name.substr(tickPos + 1), bitLength)) {
            return false;
        }
        isUnsigned = tickPos > 0 && name[tickPos - 1] == '~';
        suffixStart = isUnsigned ? tickPos - 1 : tickPos;
        return true;
    }

    [[nodiscard]] inline bool ParseFixedStringLengthSuffix(std::string_view name, std::size_t &suffixStart, uint32_t &strLength) noexcept {
        std::size_t dollarPos = name.rfind('$');
        if (dollarPos == std::string_view::npos || dollarPos + 1 >= name.size()) {
            return false;
        }
        if (!ParseSuffixLength(name.substr(dollarPos + 1), strLength)) {
            return false;
        }
        suffixStart = dollarPos;
        return true;
    }

    // Returns true if `name` ends with any known QB64 type suffix.
    [[nodiscard]] inline bool HasTypeSuffix(std::string_view name) noexcept {
        std::size_t suffixStart = 0;
        bool isUnsigned = false;
        uint32_t suffixLen = 0;
        if (ParseBitLengthSuffix(name, suffixStart, isUnsigned, suffixLen) || ParseFixedStringLengthSuffix(name, suffixStart, suffixLen)) {
            return true;
        }
        for (std::string_view suf : kQbTypeSuffixes) {
            if (name.size() >= suf.size() && name.substr(name.size() - suf.size()) == suf) {
                return true;
            }
        }
        return false;
    }

    // Returns `name` with its longest matching QB64 type suffix removed.
    // If no suffix is present the original view is returned unchanged.
    [[nodiscard]] inline std::string_view StripTypeSuffix(std::string_view name) noexcept {
        std::size_t suffixStart = 0;
        bool isUnsigned = false;
        uint32_t suffixLen = 0;
        if (ParseBitLengthSuffix(name, suffixStart, isUnsigned, suffixLen) || ParseFixedStringLengthSuffix(name, suffixStart, suffixLen)) {
            return name.substr(0, suffixStart);
        }
        for (std::string_view suf : kQbTypeSuffixes) {
            if (name.size() >= suf.size() && name.substr(name.size() - suf.size()) == suf) {
                return name.substr(0, name.size() - suf.size());
            }
        }
        return name;
    }

    // Maps the type suffix found at the end of `name` to the corresponding
    // TypeRef::Kind.  Returns TypeRef::Kind::Unknown when no suffix is present.
    [[nodiscard]] inline TypeRef::Kind TypeKindFromSuffix(std::string_view name) noexcept {
        std::size_t suffixStart = 0;
        bool isUnsigned = false;
        uint32_t suffixLen = 0;
        if (ParseBitLengthSuffix(name, suffixStart, isUnsigned, suffixLen)) {
            return isUnsigned ? TypeRef::Kind::UnsignedBit : TypeRef::Kind::Bit;
        }
        if (ParseFixedStringLengthSuffix(name, suffixStart, suffixLen)) {
            return TypeRef::Kind::FixedString;
        }
        auto endsWith = [&](std::string_view suf) noexcept -> bool { return name.size() >= suf.size() && name.substr(name.size() - suf.size()) == suf; };
        if (endsWith("~%&")) {
            return TypeRef::Kind::UnsignedOffset;
        }
        if (endsWith("~&&")) {
            return TypeRef::Kind::UnsignedInteger64;
        }
        if (endsWith("&&")) {
            return TypeRef::Kind::Integer64;
        }
        if (endsWith("~%%")) {
            return TypeRef::Kind::UnsignedByte;
        }
        if (endsWith("%%")) {
            return TypeRef::Kind::Byte;
        }
        if (endsWith("%&")) {
            return TypeRef::Kind::Offset;
        }
        if (endsWith("~%")) {
            return TypeRef::Kind::UnsignedInteger;
        }
        if (endsWith("%")) {
            return TypeRef::Kind::Integer;
        }
        if (endsWith("~&")) {
            return TypeRef::Kind::UnsignedLong;
        }
        if (endsWith("&")) {
            return TypeRef::Kind::Long;
        }
        if (endsWith("##")) {
            return TypeRef::Kind::Float;
        }
        if (endsWith("#")) {
            return TypeRef::Kind::Double;
        }
        if (endsWith("!")) {
            return TypeRef::Kind::Single;
        }
        if (endsWith("$")) {
            return TypeRef::Kind::String;
        }
        if (endsWith("~`")) {
            return TypeRef::Kind::UnsignedBit;
        }
        if (endsWith("`")) {
            return TypeRef::Kind::Bit;
        }
        return TypeRef::Kind::Unknown;
    }

    inline const UserTypeField *UserTypeInfo::FindFieldExact(std::string_view fname) const {
        for (const UserTypeField &field : fields) {
            if (field.name.size() == fname.size()) {
                bool match = true;
                for (std::size_t i = 0; i < field.name.size(); ++i) {
                    if (QBX::String::ToUpper(field.name[i]) != QBX::String::ToUpper(fname[i])) {
                        match = false;
                        break;
                    }
                }
                if (match) {
                    return &field;
                }
            }
        }
        return nullptr;
    }

    // QB64-PE accepts a type suffix on member access when it matches the field's
    // declared type (`layer.imgHandle&` for `imgHandle AS LONG`).
    inline const UserTypeField *UserTypeInfo::FindField(std::string_view fname) const {
        if (const UserTypeField *f = FindFieldExact(fname)) {
            return f;
        }
        if (!HasTypeSuffix(fname)) {
            return nullptr;
        }
        const UserTypeField *f = FindFieldExact(StripTypeSuffix(fname));
        if (!f || !f->type) {
            return nullptr;
        }
        const TypeRef::Kind want = TypeKindFromSuffix(fname);
        const TypeRef::Kind have = f->type->kind;
        if (want == have || (want == TypeRef::Kind::String && have == TypeRef::Kind::FixedString)) {
            return f;
        }
        return nullptr;
    }

    // Maps the type suffix of `name` to the corresponding BuiltinType instance.
    // Returns nullptr when no known suffix is present (caller should fall back to
    // the DEF* table or another default).
    [[nodiscard]] inline std::shared_ptr<TypeRef> TypeRefFromSuffix(std::string_view name) {
        std::size_t suffixStart = 0;
        bool isUnsigned = false;
        uint32_t suffixLen = 0;
        if (ParseBitLengthSuffix(name, suffixStart, isUnsigned, suffixLen)) {
            auto t = std::make_shared<TypeRef>();
            t->kind = isUnsigned ? TypeRef::Kind::UnsignedBit : TypeRef::Kind::Bit;
            t->fixedLength = suffixLen;
            return t;
        }
        if (ParseFixedStringLengthSuffix(name, suffixStart, suffixLen)) {
            auto t = std::make_shared<TypeRef>();
            t->kind = TypeRef::Kind::FixedString;
            t->fixedLength = suffixLen;
            return t;
        }
        switch (TypeKindFromSuffix(name)) {
        case TypeRef::Kind::UnsignedOffset:
            return BuiltinType::UnsignedOff();
        case TypeRef::Kind::UnsignedInteger64:
            return BuiltinType::UnsignedInt64();
        case TypeRef::Kind::Integer64:
            return BuiltinType::Integer64();
        case TypeRef::Kind::UnsignedByte:
            return BuiltinType::UnsignedByte();
        case TypeRef::Kind::Byte:
            return BuiltinType::Byte();
        case TypeRef::Kind::Offset:
            return BuiltinType::Offset();
        case TypeRef::Kind::UnsignedInteger:
            return BuiltinType::UnsignedInt();
        case TypeRef::Kind::Integer:
            return BuiltinType::Integer();
        case TypeRef::Kind::UnsignedLong:
            return BuiltinType::UnsignedLong();
        case TypeRef::Kind::Long:
            return BuiltinType::Long();
        case TypeRef::Kind::Float:
            return BuiltinType::Float();
        case TypeRef::Kind::Double:
            return BuiltinType::Double();
        case TypeRef::Kind::Single:
            return BuiltinType::Single();
        case TypeRef::Kind::String:
            return BuiltinType::String();
        case TypeRef::Kind::UnsignedBit:
            return BuiltinType::UnsignedBit();
        case TypeRef::Kind::Bit:
            return BuiltinType::Bit();
        default:
            return nullptr;
        }
    }

    // Returns a plain TypeRef value for the suffix of `name`.
    // Kind defaults to Single when no suffix is found (safe for parameter and
    // variable inference where a suffix-less name defaults to SINGLE).
    [[nodiscard]] inline TypeRef TypeRefValueFromSuffix(std::string_view name) noexcept {
        TypeRef t;
        std::size_t suffixStart = 0;
        bool isUnsigned = false;
        uint32_t suffixLen = 0;
        if (ParseBitLengthSuffix(name, suffixStart, isUnsigned, suffixLen)) {
            t.kind = isUnsigned ? TypeRef::Kind::UnsignedBit : TypeRef::Kind::Bit;
            t.fixedLength = suffixLen;
            return t;
        }
        if (ParseFixedStringLengthSuffix(name, suffixStart, suffixLen)) {
            t.kind = TypeRef::Kind::FixedString;
            t.fixedLength = suffixLen;
            return t;
        }
        t.kind = TypeKindFromSuffix(name);
        if (t.kind == TypeRef::Kind::Unknown) {
            t.kind = TypeRef::Kind::Single;
        }
        if (t.kind == TypeRef::Kind::Bit || t.kind == TypeRef::Kind::UnsignedBit) {
            t.fixedLength = 1;
        }
        return t;
    }

} // namespace QBC
