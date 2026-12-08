//! 进程级关闭令牌（Runtime 不依赖 tokio CancellationToken）。

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;

/// 全进程共享的关闭标志。
#[derive(Clone, Debug)]
pub struct ShutdownFlag {
    inner: Arc<AtomicBool>,
}

impl ShutdownFlag {
    pub fn new() -> Self {
        Self {
            inner: Arc::new(AtomicBool::new(false)),
        }
    }

    pub fn request(&self) {
        // [shutdown-audit] 首次请求时落调用栈审计：区分 ctrl_c / 客户端
        // Shutdown 命令 / 空载期命令等触发源（「仿真无响应」定位用）。
        // swap 与 store 语义等价；幂等重入不重复记。
        if !self.inner.swap(true, Ordering::SeqCst) {
            tracing::warn!(
                backtrace = %std::backtrace::Backtrace::force_capture(),
                "[shutdown-audit] ShutdownFlag::request() fired (backtrace = caller)"
            );
        }
    }

    pub fn is_requested(&self) -> bool {
        self.inner.load(Ordering::SeqCst)
    }
}

impl Default for ShutdownFlag {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests;
