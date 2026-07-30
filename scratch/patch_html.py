import os

html_path = r"C:\Users\admin\Documents\Project\Tractor\NewVersion_Depth\Collect_Lift_Tail_Depth\data\index.html"

with open(html_path, 'r', encoding='utf-8') as f:
    content = f.read()

target = "<!-- Chirp Sweep Configurations -->"

card_html = """<!-- Closed-Loop Control Data Collection (Vòng Kín SysID) -->
                  <section class="card" style="padding: 1.5rem;">
                      <div class="card-header" style="margin-bottom: 1rem;">
                          <span class="card-icon" style="font-size: 1.5rem;">🔄</span>
                          <span class="card-title" style="font-size: 1.25rem;">Thu Thập Dữ Liệu Vòng Kín (Closed-Loop SysID)</span>
                          <p class="card-subtitle" style="font-size: 0.85rem; color: var(--text-secondary); margin-top: 0.25rem;">Luật điều khiển: u(t) = K<sub>p_ctrl</sub> &times; (&alpha;<sub>ref</sub>(t) - &alpha;<sub>real</sub>(t))</p>
                      </div>

                      <!-- Realtime Status Display Panel -->
                      <div id="sysid-cl-status-panel" style="background: rgba(15, 23, 42, 0.6); border: 1px solid var(--panel-border); border-radius: 10px; padding: 0.75rem 1rem; margin-bottom: 1.25rem; display: grid; grid-template-columns: 1fr 1fr; gap: 0.5rem 1rem; font-size: 0.85rem;">
                          <div><span style="color: var(--text-secondary);">&alpha;<sub>ref</sub>(t) Đặt:</span> <strong id="sysid-cl-disp-ref" style="color: #f59e0b; font-size: 1rem;">--</strong></div>
                          <div><span style="color: var(--text-secondary);">&alpha;<sub>real</sub>(t) Đo:</span> <strong id="sysid-cl-disp-real" style="color: var(--accent-purple); font-size: 1rem;">--</strong></div>
                          <div><span style="color: var(--text-secondary);">Sai số e(t):</span> <strong id="sysid-cl-disp-err" style="color: var(--accent-cyan); font-size: 0.95rem;">--</strong></div>
                          <div><span style="color: var(--text-secondary);">Tín hiệu u(t):</span> <strong id="sysid-cl-disp-u" style="color: var(--accent-red); font-size: 0.95rem;">--</strong></div>
                      </div>

                      <div class="control-grid" style="display: grid; grid-template-columns: 1fr 1fr; gap: 1rem;">
                          <div>
                              <label class="control-label">Hệ số K<sub>p_ctrl</sub>:</label>
                              <input type="number" id="sysid-cl-kp" class="control-input" value="0.05" step="0.005" min="0.001" max="2.0">
                          </div>
                          <div>
                              <label class="control-label">PWM Tối đa (|u|<sub>max</sub>):</label>
                              <input type="number" id="sysid-cl-max-pwm" class="control-input" value="1.0" step="0.05" min="0.1" max="1.0">
                          </div>
                          <div>
                              <label class="control-label">Góc bắt đầu &alpha;<sub>start</sub> (°):</label>
                              <input type="number" id="sysid-cl-alpha-start" class="control-input" value="15.0" step="0.5" min="0" max="40">
                          </div>
                          <div>
                              <label class="control-label">Góc kết thúc &alpha;<sub>end</sub> (°):</label>
                              <input type="number" id="sysid-cl-alpha-end" class="control-input" value="25.0" step="0.5" min="0" max="40">
                          </div>
                          <div>
                              <label class="control-label">Bước nhảy angle_step (°):</label>
                              <input type="number" id="sysid-cl-alpha-step" class="control-input" value="2.5" step="0.5" min="0.5" max="10.0">
                          </div>
                          <div>
                              <label class="control-label">Thời gian giữ nấc (Giây):</label>
                              <input type="number" id="sysid-cl-hold-time" class="control-input" value="5.0" step="0.5" min="1.0" max="60.0">
                          </div>
                          <div style="grid-column: span 2;">
                              <label class="control-label">Dạng tín hiệu đặt &alpha;<sub>ref</sub>(t):</label>
                              <select id="sysid-cl-profile" class="control-input" style="background: rgba(15, 23, 42, 0.5); color: var(--text-primary); border: 1px solid var(--panel-border); border-radius: 6px; padding: 0.5rem; font-size: 0.9rem; width:100%; height: 38px; outline:none;">
                                  <option value="staircase">Bậc thang khứ hồi (Staircase: 15° ➔ 25° ➔ 15°)</option>
                                  <option value="step_up">Nhảy nấc đơn (Single Step: 15° ➔ 25°)</option>
                                  <option value="square">Xung vuông lặp lại (Square Wave: 15° ↔ 25°)</option>
                              </select>
                          </div>
                          <div style="grid-column: span 2;">
                              <label class="control-label">Deadzone Bù Ma Sát (0.0 - 0.5):</label>
                              <input type="number" id="sysid-cl-deadzone" class="control-input" value="0.0" step="0.01" min="0.0" max="0.5">
                          </div>
                      </div>

                      <div style="display: flex; gap: 1rem; margin-top: 1.25rem;">
                          <button id="btn-sysid-cl-start" class="btn btn-cyan" onclick="startClosedLoopSysID()" style="flex: 1; font-weight: bold; padding: 0.8rem; font-size: 0.95rem;">🚀 Bắt đầu Vòng Kín</button>
                          <button id="btn-sysid-cl-stop" class="btn btn-red" onclick="stopClosedLoopSysID()" style="flex: 1; font-weight: bold; padding: 0.8rem; font-size: 0.95rem; display: none;">⏹️ Dừng Vòng Kín</button>
                      </div>
                  </section>\n\n"""

if target in content:
    new_content = content.replace(target, card_html + target, 1)
    with open(html_path, 'w', encoding='utf-8') as f:
        f.write(new_content)
    print("SUCCESSFULLY PATCHED")
else:
    print("TARGET NOT FOUND")
