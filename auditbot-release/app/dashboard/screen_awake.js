/* Screen only: no control messages or background heartbeat. */
class ScreenAwake {
  constructor(navigator, document, show) {
    this.navigator = navigator; this.document = document; this.show = show;
    this.wanted = false; this.lock = null; this.pending = false; this.denied = false;
    document.addEventListener('visibilitychange', () => {
      this.denied = false;
      this.update(this.wanted);
    });
  }
  async update(wanted) {
    if (wanted && !this.wanted) this.denied = false;
    this.wanted = wanted;
    if (!wanted) {
      const lock = this.lock; this.lock = null;
      if (lock) await lock.release().catch(() => {});
      this.show(''); return;
    }
    if (this.document.visibilityState !== 'visible') {
      this.show('页面已在后台；请返回控制页面'); return;
    }
    if (!this.navigator.wakeLock) {
      this.show('请关闭电脑自动锁屏/睡眠，保持此页前台'); return;
    }
    if (this.denied || this.lock || this.pending) return;
    this.pending = true;
    try {
      const lock = await this.navigator.wakeLock.request('screen');
      if (!this.wanted || this.document.visibilityState !== 'visible') {
        await lock.release(); return;
      }
      this.lock = lock;
      this.show('任务执行中 · 已请求保持屏幕常亮');
      lock.addEventListener('release', () => {
        if (this.lock !== lock) return;
        this.lock = null; this.denied = true;
        if (this.wanted) this.show('屏幕常亮已失效，请保持此页前台并关闭自动睡眠');
      });
    } catch (_) {
      this.denied = true;
      if (this.wanted) this.show('无法保持屏幕常亮，请关闭电脑自动锁屏/睡眠');
    } finally {
      this.pending = false;
    }
  }
}
