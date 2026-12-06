#pragma once

#include "qbx.hpp"
#include <cstdint>

// Sentinel used by the generated error-dispatch machinery to mean
// "no resume target chosen yet".  Statement IDs start at 1, so 0 is safe.
#ifndef QBC_ERROR_RESUME_SENTINEL
#    define QBC_ERROR_RESUME_SENTINEL (0)
#endif

// Emits a sequencing label for a BASIC statement.
#define QBC_STMT_LABEL(id) __qbc_stmt_##id:

// Declares the resume-state variables every generated function needs.
#define QBC_RESUME_VARS()                                                                                                                                      \
    int64_t __qbc_resume_stmt = 0;                                                                                                                             \
    int64_t __qbc_resume_retry_stmt = 0;                                                                                                                       \
    int64_t __qbc_resume_next_stmt = 0;                                                                                                                        \
    std::vector<void *> __qbc_gosub_stack;                                                                                                                     \
    void *__qbc_gosub_return = nullptr;                                                                                                                        \
    (void)__qbc_resume_stmt;                                                                                                                                   \
    (void)__qbc_resume_retry_stmt;                                                                                                                             \
    (void)__qbc_resume_next_stmt;                                                                                                                              \
    (void)__qbc_gosub_stack;                                                                                                                                   \
    (void)__qbc_gosub_return

// One-shot main() runtime initialisation.
#define QBC_MAIN_INIT(mode, hidden)                                                                                                                            \
    QBX::Console::Initialize(static_cast<int32_t>(mode));                                                                                                      \
    if ((mode) != 2) {                                                                                                                                         \
        if ((hidden)) {                                                                                                                                        \
            QBX::Graphics::SetInitiallyHidden(true);                                                                                                           \
            QBX::Graphics::SetSuppressAutoCreate(true);                                                                                                        \
        } else {                                                                                                                                               \
            QBX::Graphics::SetInitiallyHidden(false);                                                                                                          \
            QBX::Graphics::EnsureInit();                                                                                                                       \
        }                                                                                                                                                      \
    }

// Common prefix for per-statement error checking.  Returns true if the
// pending error is RESUME NEXT (in which case the caller should jump to
// __qbc_resume_dispatch).  Returns false for all other handler paths; the
// caller must then invoke the per-function dispatch function.
static inline bool QBC_HandleError(int64_t stmtId, int32_t line, const char *includedFile, const char *mainFile, int64_t &resumeStmt, int64_t &retryStmt,
                                   int64_t &nextStmt) {
    QBX::Error::SetLineInfo(line, includedFile, mainFile);
    if (QBX::Error::GetGotoLine() == 0) {
        QBX::Error::AbortUnhandled();
    }
    QBX::Error::SetHandling(true);
    QBX::Error::SetErr(static_cast<QBX::Error::Code>(QBX::Error::ConsumePending()));
    retryStmt = stmtId;
    nextStmt = stmtId + 1;
    if (QBX::Error::GetGotoLine() == -1) {
        QBX::Error::SetHandling(false);
        QBX::Error::SetErr(QBX::Error::Code::NoError);
        if (nextStmt != 0) {
            resumeStmt = nextStmt;
            return true;
        }
        QBX::Error::AbortUnhandled();
    }
    resumeStmt = QBC_ERROR_RESUME_SENTINEL;
    return false;
}

// Per-statement error check.  Must be used inside a function that declares
// QBC_RESUME_VARS() and provides a __qbc_resume_dispatch label.
// External declaration for the globally emitted error dispatcher

// Out-of-line halves of QBC_ERROR_CHECK. The macro runs after every statement, so
// its expansion must stay tiny: a large program (DRAW, ~180k statements) otherwise
// exhausts Clang's source-location space ("translation unit is too large").
// Returns true when the caller must jump to its __qbc_resume_dispatch label;
// otherwise it throws, exactly as the inline expansion did.
[[gnu::noinline]] static bool QBC_ErrorCheckSlow(int64_t stmtId, int32_t line, const char *file, const char *mainFile, int64_t &resumeStmt,
                                        int64_t &retryStmt, int64_t &nextStmt, int64_t (*globalDispatch)(int64_t)) {
    if (QBC_HandleError(stmtId, line, file, mainFile, resumeStmt, retryStmt, nextStmt)) {
        return true;
    }
    int64_t __qbc_err_action = globalDispatch(QBX::Error::GetGotoLine());
    if (__qbc_err_action == 1) {
        QBX::Error::SetHandling(false);
        QBX::Error::SetErr(QBX::Error::Code::NoError);
        resumeStmt = nextStmt;
        if (resumeStmt != 0) {
            return true;
        }
        QBX::Error::Raise(QBX::Error::Code::NoResume);
    } else if (__qbc_err_action == 2) {
        QBX::Error::SetHandling(false);
        QBX::Error::SetErr(QBX::Error::Code::NoError);
        resumeStmt = retryStmt;
        if (resumeStmt != 0) {
            return true;
        }
        QBX::Error::Raise(QBX::Error::Code::NoResume);
    } else if (__qbc_err_action < 0) {
        throw QBX::ResumeException(-__qbc_err_action);
    }
    throw QBX::ResumeException(QBX::Error::GetGotoLine());
}

[[gnu::noinline]] static void QBC_PollEvents() {
    QBX::Timer::EventTick = 0;
    for (auto __qbc_sig_inv = QBX::Signal::TryFire(); __qbc_sig_inv.handler; __qbc_sig_inv = QBX::Signal::TryFire()) {
        int64_t __qbc_sig_action = 0;
        {
            struct __QbcSigGuard {
                int64_t s;
                ~__QbcSigGuard() {
                    QBX::Signal::EndHandler(s);
                }
            } __guard{__qbc_sig_inv.sig};
            __qbc_sig_action = __qbc_sig_inv.handler();
        }
        if (__qbc_sig_action < 0) {
            throw QBX::ResumeException(-__qbc_sig_action);
        }
    }
    for (auto __qbc_uev_inv = QBX::UEvent::TryFire(); __qbc_uev_inv.handler; __qbc_uev_inv = QBX::UEvent::TryFire()) {
        int64_t __qbc_uev_action = 0;
        {
            struct __QbcUevGuard {
                int64_t c;
                ~__QbcUevGuard() {
                    QBX::UEvent::EndHandler(c);
                }
            } __guard{__qbc_uev_inv.channel};
            __qbc_uev_action = __qbc_uev_inv.handler();
        }
        if (__qbc_uev_action < 0) {
            throw QBX::ResumeException(-__qbc_uev_action);
        }
    }
    if (auto __qbc_timer_handler = QBX::Timer::TryFire()) {
        int64_t __qbc_timer_action = __qbc_timer_handler();
        if (__qbc_timer_action < 0) {
            throw QBX::ResumeException(-__qbc_timer_action);
        }
    }
    for (auto __qbc_strig_inv = QBX::InputState::StrigTryFire(); __qbc_strig_inv.handler; __qbc_strig_inv = QBX::InputState::StrigTryFire()) {
        int64_t __qbc_strig_action = 0;
        {
            struct __QbcStrigGuard {
                int64_t idx;
                ~__QbcStrigGuard() {
                    QBX::InputState::StrigEndHandler(idx);
                }
            } __guard{__qbc_strig_inv.index};
            __qbc_strig_action = __qbc_strig_inv.handler();
        }
        if (__qbc_strig_action < 0) {
            throw QBX::ResumeException(-__qbc_strig_action);
        }
    }
}

#define QBC_ERROR_CHECK(stmtId, line, file, mainFile) \
    do { \
        if (QBX::Error::IsPending() && QBC_ErrorCheckSlow(stmtId, line, file, mainFile, __qbc_resume_stmt, __qbc_resume_retry_stmt, \
                                                         __qbc_resume_next_stmt, QBC_GlobalErrorDispatch)) { \
            goto __qbc_resume_dispatch; \
        } \
        if (++QBX::Timer::EventTick > 1024) { \
            QBC_PollEvents(); \
        } \
    } while (false)
