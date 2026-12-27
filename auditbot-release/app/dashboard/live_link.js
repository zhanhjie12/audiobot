/* Bounded foreground requests: no replayed heartbeats or queued video frames. */
function mergeStopStatus(control, stop) {
  // Stop pushes carry hardware state, while control replies own lease/busy state.
  const merged = {...control, ...stop, operator:!!control?.operator, busy:!!control?.busy};
  merged.control_link = control?.control_link;
  merged.release_ready = !!stop.release_ready && merged.operator && !merged.busy;
  merged.reason = !merged.operator ? 'no_control' : merged.busy ? 'task_busy' : stop.reason || '';
  merged.message = merged.reason==='no_control' ? '尚未取得控制权，请点击“获取控制权”'
    : merged.reason==='task_busy' ? '任务正在规划或执行，请保持控制页面在前台'
    : stop.current_diagnostic?.summary || '';
  return merged;
}

class SingleHeartbeat {
  constructor(socket, render, status, now = () => performance.now()) {
    this.socket = socket; this.render = render; this.status = status; this.now = now;
    this.pending = false; this.generation = 0; this.pauseUntil = 0;
  }
  reset() { this.generation++; this.pending = false; this.pauseUntil = 0; }
  tick() {
    if (!this.socket.connected || this.pending || this.now() < this.pauseUntil) return;
    this.pending = true;
    const generation = this.generation, started = this.now();
    this.socket.volatile.timeout(300).emit('operator_heartbeat', {}, (error, reply) => {
      if (generation !== this.generation) return;
      this.pending = false;
      const transport = this.socket.io.engine?.transport?.name || '连接中';
      if (error) {
        // A one-way link must not keep the 500 ms operator lease alive.
        this.pauseUntil = this.now() + 600;
        this.status('控制确认超时 · 暂停续约 · ' + transport);
        return;
      }
      const gap=reply?.control?.control_link?.max_gap_s;
      const jitter=Number.isFinite(gap)?` · 最大心跳间隔${Math.round(gap*1000)}ms`:'';
      this.status(`控制 ${Math.round(this.now()-started)}ms · ${transport==='websocket'?'WebSocket':'轮询'}${jitter}`);
      this.render(reply?.control);
    });
  }
}

// Use a monotonic local clock. Only a strictly newer source frame renews a stream.
class StreamWatch {
  constructor(now = () => performance.now()) {
    this.now = now;
    this.timeout = 700;
    this.clear();
  }
  clear() { this.streams = new Map(); }
  accept(key, stamp) {
    if (!Number.isFinite(stamp) || stamp <= (this.streams.get(key)?.stamp ?? -Infinity)) return false;
    this.streams.set(key, {stamp, at:this.now()});
    return true;
  }
  stale(key) {
    const sample = this.streams.get(key);
    return !sample || this.now() - sample.at >= this.timeout;
  }
}

class LatestCamera {
  constructor(fetchFrame, show, enabled) {
    this.fetchFrame = fetchFrame; this.show = show; this.enabled = enabled;
    this.pending = false; this.stamp = '';
  }
  async tick() {
    if (this.pending || !this.enabled()) return;
    this.pending = true;
    const controller = new AbortController();
    const timer = setTimeout(() => controller.abort(), 500);
    try {
      const response = await this.fetchFrame('/camera/latest.jpg?after='+encodeURIComponent(this.stamp),
        {cache:'no-store', signal:controller.signal});
      if (response.status === 204 || !response.ok) return;
      const stamp = response.headers.get('X-Source-Stamp');
      if (!stamp || !Number.isFinite(Number(stamp))) return;
      const data = await response.blob();
      if (controller.signal.aborted || !this.enabled() ||
          (this.stamp && Number(stamp) <= Number(this.stamp))) return;
      await this.show(data, Number(stamp));
      this.stamp = stamp;
    } catch (_) {
      // Existing source-age indicator marks old imagery offline. Never invent a new stamp.
    } finally {
      clearTimeout(timer); this.pending = false;
    }
  }
}
