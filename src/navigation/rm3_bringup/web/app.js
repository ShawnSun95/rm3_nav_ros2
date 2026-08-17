(() => {
  const $ = (id) => document.getElementById(id);
  const state = {
    ros: null, connected: false, map: null, odom: null, goal: null,
    goalYaw: 0, dragging: false, scale: 1, panX: 0, panY: 0,
    navGoal: null, navStarted: 0, cmdTimer: null, activeDrive: null
  };
  const canvas = $('mapCanvas');
  const ctx = canvas.getContext('2d');
  const defaultBridge = `ws://${location.hostname || 'localhost'}:9090`;
  let bridgeUrl = localStorage.getItem('rm3.bridge') || defaultBridge;

  function toast(message) {
    $('toast').textContent = message;
    $('toast').classList.add('show');
    clearTimeout(toast.timer);
    toast.timer = setTimeout(() => $('toast').classList.remove('show'), 2200);
  }

  function setConnected(connected) {
    state.connected = connected;
    $('connectionDot').className = `dot ${connected ? 'online' : 'offline'}`;
    $('connectionText').textContent = connected ? '系统在线' : '连接断开';
    $('endpointText').textContent = bridgeUrl.replace(/^wss?:\/\//, '');
    $('robotStateBadge').textContent = connected ? '在线' : '离线';
    $('robotStateBadge').classList.toggle('online', connected);
    if (!connected) stopDrive();
  }

  function connect() {
    if (!window.ROSLIB) {
      setConnected(false);
      $('connectionText').textContent = '组件加载失败';
      toast('无法加载 roslib，请检查网络');
      return;
    }
    if (state.ros) state.ros.close();
    $('connectionText').textContent = '正在连接';
    $('connectionDot').className = 'dot';
    const ros = state.ros = new ROSLIB.Ros({ url: bridgeUrl });
    ros.on('connection', () => { setConnected(true); bindTopics(); });
    ros.on('error', () => setConnected(false));
    ros.on('close', () => {
      setConnected(false);
      if (state.ros === ros) setTimeout(connect, 3000);
    });
  }

  function topic(name, messageType) {
    return new ROSLIB.Topic({ ros: state.ros, name, messageType });
  }

  function bindTopics() {
    state.cmdPub = topic('/cmd_vel', 'geometry_msgs/Twist');
    topic('/map', 'nav_msgs/OccupancyGrid').subscribe((msg) => {
      state.map = msg;
      $('mapEmpty').classList.add('hidden');
      draw();
    });
    topic('/odom', 'nav_msgs/Odometry').subscribe((msg) => {
      state.odom = msg;
      const p = msg.pose.pose.position, t = msg.twist.twist;
      $('positionX').textContent = Number(p.x).toFixed(2);
      $('positionY').textContent = Number(p.y).toFixed(2);
      $('linearSpeed').textContent = Math.hypot(t.linear.x, t.linear.y).toFixed(2);
      $('angularSpeed').textContent = Math.abs(t.angular.z).toFixed(2);
      updateGoalDistance();
      draw();
    });
    topic('/battery_state', 'sensor_msgs/BatteryState').subscribe((msg) => {
      let percent = Number(msg.percentage);
      if (percent <= 1) percent *= 100;
      percent = Math.max(0, Math.min(100, percent));
      $('batteryValue').textContent = `${Math.round(percent)}%`;
      $('batteryVoltage').textContent = Number.isFinite(msg.voltage) ? `${msg.voltage.toFixed(1)} V` : '电池在线';
      $('batteryFill').style.width = `${percent}%`;
      $('batteryFill').style.background = percent < 20 ? 'var(--red)' : percent < 40 ? 'var(--amber)' : 'var(--green)';
    });
  }

  function resize() {
    const rect = canvas.getBoundingClientRect(), ratio = devicePixelRatio || 1;
    canvas.width = Math.round(rect.width * ratio);
    canvas.height = Math.round(rect.height * ratio);
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    draw();
  }

  function mapTransform() {
    const rect = canvas.getBoundingClientRect();
    if (!state.map) return { s: 25 * state.scale, ox: rect.width / 2, oy: rect.height / 2 };
    const info = state.map.info;
    const fit = Math.min(rect.width / (info.width * info.resolution), rect.height / (info.height * info.resolution)) * .9;
    const s = fit * state.scale;
    const ox = (rect.width - info.width * info.resolution * s) / 2 + state.panX;
    const oy = (rect.height + info.height * info.resolution * s) / 2 + state.panY;
    return { s, ox, oy };
  }

  function worldToCanvas(x, y) {
    const tr = mapTransform(), origin = state.map?.info.origin.position || { x: 0, y: 0 };
    return { x: tr.ox + (x - origin.x) * tr.s, y: tr.oy - (y - origin.y) * tr.s };
  }
  function canvasToWorld(x, y) {
    const tr = mapTransform(), origin = state.map?.info.origin.position || { x: 0, y: 0 };
    return { x: (x - tr.ox) / tr.s + origin.x, y: (tr.oy - y) / tr.s + origin.y };
  }
  function yawFromQuaternion(q) {
    return Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
  }

  function draw() {
    const w = canvas.clientWidth, h = canvas.clientHeight;
    ctx.clearRect(0, 0, w, h);
    if (state.map) {
      const { info, data } = state.map, tr = mapTransform();
      const image = document.createElement('canvas');
      image.width = info.width; image.height = info.height;
      const ic = image.getContext('2d'), pixels = ic.createImageData(info.width, info.height);
      for (let i = 0; i < data.length; i++) {
        const v = data[i], c = v < 0 ? 25 : v > 65 ? 72 : 220 - Math.round(v * 1.3);
        const a = v < 0 ? 55 : 235, j = ((info.height - 1 - Math.floor(i / info.width)) * info.width + (i % info.width)) * 4;
        pixels.data[j] = c * .68; pixels.data[j + 1] = c; pixels.data[j + 2] = c * .85; pixels.data[j + 3] = a;
      }
      ic.putImageData(pixels, 0, 0);
      ctx.imageSmoothingEnabled = false;
      ctx.drawImage(image, tr.ox, tr.oy - info.height * info.resolution * tr.s, info.width * info.resolution * tr.s, info.height * info.resolution * tr.s);
    }
    if (state.goal) {
      const g = worldToCanvas(state.goal.x, state.goal.y);
      ctx.strokeStyle = '#45e6a1'; ctx.fillStyle = '#45e6a1'; ctx.lineWidth = 2;
      ctx.beginPath(); ctx.arc(g.x, g.y, 10, 0, Math.PI * 2); ctx.stroke();
      ctx.beginPath(); ctx.moveTo(g.x, g.y); ctx.lineTo(g.x + Math.cos(state.goalYaw) * 28, g.y - Math.sin(state.goalYaw) * 28); ctx.stroke();
      ctx.beginPath(); ctx.arc(g.x, g.y, 3, 0, Math.PI * 2); ctx.fill();
    }
    if (state.odom) {
      const p = state.odom.pose.pose.position, q = state.odom.pose.pose.orientation;
      const r = worldToCanvas(p.x, p.y), yaw = yawFromQuaternion(q);
      ctx.save(); ctx.translate(r.x, r.y); ctx.rotate(-yaw);
      ctx.shadowBlur = 18; ctx.shadowColor = '#45e6a1'; ctx.fillStyle = '#45e6a1';
      ctx.beginPath(); ctx.moveTo(15, 0); ctx.lineTo(-10, -9); ctx.lineTo(-6, 0); ctx.lineTo(-10, 9); ctx.closePath(); ctx.fill(); ctx.restore();
    }
  }

  function pointerPos(e) {
    const r = canvas.getBoundingClientRect();
    return { x: e.clientX - r.left, y: e.clientY - r.top };
  }
  canvas.addEventListener('pointerdown', (e) => {
    if (!state.connected || !state.map) return toast('请先连接并等待地图');
    const p = pointerPos(e);
    state.goal = canvasToWorld(p.x, p.y);
    state.goalYaw = 0; state.dragging = true;
    canvas.setPointerCapture(e.pointerId);
    $('startNavBtn').disabled = false;
    $('missionText').textContent = '目标已设定';
    updateGoalDistance(); draw();
  });
  canvas.addEventListener('pointermove', (e) => {
    if (!state.dragging || !state.goal) return;
    const p = pointerPos(e), g = worldToCanvas(state.goal.x, state.goal.y);
    state.goalYaw = Math.atan2(g.y - p.y, p.x - g.x);
    draw();
  });
  canvas.addEventListener('pointerup', () => { state.dragging = false; });

  function updateGoalDistance() {
    if (!state.goal || !state.odom) return $('goalDistance').textContent = '—';
    const p = state.odom.pose.pose.position;
    $('goalDistance').textContent = `${Math.hypot(state.goal.x - p.x, state.goal.y - p.y).toFixed(1)} m`;
  }

  function startNavigation() {
    if (!state.connected || !state.goal) return;
    const action = new ROSLIB.Action({
      ros: state.ros, name: '/navigate_to_pose',
      actionType: 'nav2_msgs/NavigateToPose'
    });
    const qz = Math.sin(state.goalYaw / 2), qw = Math.cos(state.goalYaw / 2);
    const goalMessage = { pose: { header: { frame_id: 'map' }, pose: {
        position: { x: state.goal.x, y: state.goal.y, z: 0 },
        orientation: { x: 0, y: 0, z: qz, w: qw }
      }}};
    const goalId = action.sendGoal(goalMessage, () => {
      $('missionText').textContent = '任务完成';
      $('cancelNavBtn').disabled = true; state.navGoal = null;
    }, () => {
      $('missionText').textContent = '导航中';
    }, (error) => {
      $('missionText').textContent = '导航失败';
      $('cancelNavBtn').disabled = true; state.navGoal = null;
      toast(`导航失败：${error}`);
    });
    state.navGoal = { action, goalId };
    state.navStarted = Date.now();
    $('missionText').textContent = '正在规划';
    $('cancelNavBtn').disabled = false;
    toast('导航目标已下发');
  }
  function cancelNavigation() {
    if (state.navGoal) state.navGoal.action.cancelGoal(state.navGoal.goalId);
    state.navGoal = null; state.navStarted = 0;
    $('missionText').textContent = '任务已取消';
    $('cancelNavBtn').disabled = true;
  }

  function publishVelocity(linear, angular) {
    if (!state.connected || !state.cmdPub) return;
    state.cmdPub.publish(new ROSLIB.Message({
      linear: { x: linear, y: 0, z: 0 }, angular: { x: 0, y: 0, z: angular }
    }));
  }
  function drive(kind) {
    if (!$('teleopToggle').checked || !state.connected) return;
    stopDrive();
    const speed = Number($('speedRange').value), turn = .35;
    const commands = { forward: [speed, 0], backward: [-Math.min(speed, .3), 0], left: [0, turn], right: [0, -turn], stop: [0, 0] };
    const cmd = commands[kind]; if (!cmd) return;
    state.activeDrive = kind; publishVelocity(...cmd);
    if (kind !== 'stop') state.cmdTimer = setInterval(() => publishVelocity(...cmd), 100);
  }
  function stopDrive() {
    clearInterval(state.cmdTimer); state.cmdTimer = null; state.activeDrive = null;
    document.querySelectorAll('[data-drive]').forEach((b) => b.classList.remove('pressed'));
    if (state.connected) publishVelocity(0, 0);
  }
  document.querySelectorAll('[data-drive]').forEach((button) => {
    const kind = button.dataset.drive;
    button.addEventListener('pointerdown', (e) => { e.preventDefault(); button.classList.add('pressed'); drive(kind); });
    button.addEventListener('pointerup', stopDrive);
    button.addEventListener('pointerleave', stopDrive);
  });
  const keys = { w: 'forward', ArrowUp: 'forward', s: 'backward', ArrowDown: 'backward', a: 'left', ArrowLeft: 'left', d: 'right', ArrowRight: 'right', ' ': 'stop' };
  addEventListener('keydown', (e) => {
    if (e.repeat || !keys[e.key] || /INPUT/.test(e.target.tagName)) return;
    e.preventDefault(); drive(keys[e.key]);
  });
  addEventListener('keyup', (e) => { if (keys[e.key]) stopDrive(); });
  addEventListener('blur', stopDrive);

  $('teleopToggle').addEventListener('change', (e) => {
    $('teleopBody').classList.toggle('disabled', !e.target.checked);
    if (!e.target.checked) stopDrive();
  });
  $('speedRange').addEventListener('input', (e) => $('speedLabel').textContent = `${Number(e.target.value).toFixed(2)} m/s`);
  $('startNavBtn').addEventListener('click', startNavigation);
  $('cancelNavBtn').addEventListener('click', cancelNavigation);
  $('clearGoalBtn').addEventListener('click', () => {
    state.goal = null; $('startNavBtn').disabled = true; $('goalDistance').textContent = '—';
    $('missionText').textContent = '待命'; draw();
  });
  $('emergencyBtn').addEventListener('click', () => {
    cancelNavigation(); stopDrive();
    for (let i = 0; i < 5; i++) setTimeout(() => publishVelocity(0, 0), i * 60);
    toast('已发送紧急停止指令');
  });
  $('zoomIn').addEventListener('click', () => { state.scale = Math.min(4, state.scale * 1.2); draw(); });
  $('zoomOut').addEventListener('click', () => { state.scale = Math.max(.5, state.scale / 1.2); draw(); });
  $('centerBtn').addEventListener('click', () => { state.scale = 1; state.panX = state.panY = 0; draw(); });
  $('settingsBtn').addEventListener('click', () => { $('bridgeInput').value = bridgeUrl; $('settingsDialog').showModal(); });
  $('saveBridgeBtn').addEventListener('click', () => {
    const value = $('bridgeInput').value.trim();
    if (value) { bridgeUrl = value; localStorage.setItem('rm3.bridge', value); connect(); }
  });
  setInterval(() => {
    if (!state.navStarted) return $('runTime').textContent = '00:00';
    const seconds = Math.floor((Date.now() - state.navStarted) / 1000);
    $('runTime').textContent = `${String(Math.floor(seconds / 60)).padStart(2, '0')}:${String(seconds % 60).padStart(2, '0')}`;
  }, 1000);
  new ResizeObserver(resize).observe(canvas);
  connect();
})();
