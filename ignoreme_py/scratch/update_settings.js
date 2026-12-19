const fs = require('fs');
const path = require('path');

const targetFile = path.resolve(__dirname, '../dashboard/src/components/Settings/SettingsView.jsx');
let content = fs.readFileSync(targetFile, 'utf8');

// 1. Imports update
const oldImport = `import { 
  Settings, 
  Gamepad2, 
  Server, 
  Sliders, 
  Check, 
  RotateCcw, 
  Info, 
  Activity, 
  CheckCircle2, 
  Palette, 
  Eye, 
  Sun, 
  Moon, 
  Sparkles, 
  Image as ImageIcon, 
  Zap, 
  Wallpaper
} from 'lucide-react';
import { useROV, DEFAULT_JOYSTICK_CONFIG } from '../../context/ROVContext';`;

// Regex replace imports to handle any whitespace variation
content = content.replace(/import\s*\{\s*Settings[\s\S]*?from\s*'lucide-react';\s*import\s*\{\s*useROV,\s*DEFAULT_JOYSTICK_CONFIG\s*\}\s*from\s*'\.\.\/\.\.\/context\/ROVContext';/, 
`import { 
  Settings, 
  Gamepad2, 
  Server, 
  Sliders, 
  Check, 
  RotateCcw, 
  Info, 
  Activity, 
  CheckCircle2, 
  Palette, 
  Eye, 
  Sun, 
  Moon, 
  Sparkles, 
  Image as ImageIcon, 
  Zap, 
  Wallpaper,
  Keyboard,
  Compass,
  X
} from 'lucide-react';
import { 
  useROV, 
  DEFAULT_JOYSTICK_CONFIG, 
  DEFAULT_KEYBOARD_CONFIG 
} from '../../context/ROVContext';`);

// 2. Add GAMEPAD_ACTIONS, KEYBOARD_ACTIONS, formatGamepadButton, formatKeyName after BUTTON_NAMES_MAP
const actionTablesCode = `
export const GAMEPAD_ACTIONS = [
  { key: 'armToggle', name: 'Arm / Disarm Motors' },
  { key: 'brake', name: 'Motor Stop / Emergency Brake' },
  { key: 'resetEsp', name: 'Reset ESP32 Hardware' },
  { key: 'speedMode', name: 'Speed Mode Preset' },
  { key: 'autoMode', name: 'Toggle Auto Mode' },
  { key: 'tiltUp', name: 'Camera Tilt Up' },
  { key: 'tiltDown', name: 'Camera Tilt Down' },
  { key: 'gripperOpen', name: 'Gripper Open' },
  { key: 'gripperClose', name: 'Gripper Close' },
  { key: 'dpadUp', name: 'Forward (D-Pad Up)' },
  { key: 'dpadDown', name: 'Reverse (D-Pad Down)' },
  { key: 'dpadLeft', name: 'Turn Left (Snap -90°)' },
  { key: 'dpadRight', name: 'Turn Right (Snap +90°)' },
];

export const KEYBOARD_ACTIONS = [
  { key: 'surgeForward', name: 'Surge Forward' },
  { key: 'surgeBackward', name: 'Surge Backward' },
  { key: 'swayLeft', name: 'Sway Left (Strafe)' },
  { key: 'swayRight', name: 'Sway Right (Strafe)' },
  { key: 'heaveUp', name: 'Heave Up (Ascend)' },
  { key: 'heaveDown', name: 'Heave Down (Descend)' },
  { key: 'yawLeft', name: 'Yaw Turn Left' },
  { key: 'yawRight', name: 'Yaw Turn Right' },
  { key: 'speedMode', name: 'Speed Mode Preset' },
  { key: 'armToggle', name: 'Arm / Disarm Motors' },
  { key: 'brake', name: 'Motor Stop / Emergency Brake' },
  { key: 'tiltUp', name: 'Camera Tilt Up' },
  { key: 'tiltDown', name: 'Camera Tilt Down' },
  { key: 'gripperOpen', name: 'Gripper Open' },
  { key: 'gripperClose', name: 'Gripper Close' },
  { key: 'autoMode', name: 'Toggle Auto Mode' },
  { key: 'resetEsp', name: 'Reset ESP32 Hardware' },
];

export const formatGamepadButton = (btnIdx) => {
  if (btnIdx === null || btnIdx === undefined || btnIdx < 0) return null;
  const names = {
    0: 'A / Cross',
    1: 'B / Circle',
    2: 'X / Square',
    3: 'Y / Triangle',
    4: 'LB / L1',
    5: 'RB / R1',
    6: 'LT / L2',
    7: 'RT / R2',
    8: 'Back / Select',
    9: 'Start',
    10: 'L3 Click',
    11: 'R3 Click',
    12: 'D-Pad Up',
    13: 'D-Pad Down',
    14: 'D-Pad Left',
    15: 'D-Pad Right',
  };
  return names[btnIdx] || \`Button \${btnIdx}\`;
};

export const formatKeyName = (code) => {
  if (!code) return null;
  const map = {
    KeyW: 'W',
    KeyA: 'A',
    KeyS: 'S',
    KeyD: 'D',
    KeyQ: 'Q',
    KeyE: 'E',
    KeyR: 'R',
    KeyF: 'F',
    KeyO: 'O',
    KeyP: 'P',
    KeyX: 'X',
    KeyM: 'M',
    KeyC: 'C',
    KeyV: 'V',
    KeyB: 'B',
    KeyH: 'H',
    KeyJ: 'J',
    KeyK: 'K',
    KeyL: 'L',
    KeyI: 'I',
    KeyU: 'U',
    KeyZ: 'Z',
    Space: 'SPACE',
    Tab: 'TAB',
    ShiftLeft: 'L-SHIFT',
    ShiftRight: 'R-SHIFT',
    ControlLeft: 'L-CTRL',
    ControlRight: 'R-CTRL',
    AltLeft: 'L-ALT',
    AltRight: 'R-ALT',
    Backspace: 'BACKSPACE',
    Delete: 'DELETE',
    Enter: 'ENTER',
    ArrowUp: '↑ UP',
    ArrowDown: '↓ DOWN',
    ArrowLeft: '← LEFT',
    ArrowRight: '→ RIGHT',
    BracketLeft: '[',
    BracketRight: ']',
    Minus: '-',
    Equal: '=',
    Digit1: '1',
    Digit2: '2',
    Digit3: '3',
    Digit4: '4',
    Digit5: '5',
  };
  if (map[code]) return map[code];
  if (code.startsWith('Key')) return code.replace('Key', '');
  if (code.startsWith('Digit')) return code.replace('Digit', '');
  return code;
};
`;

content = content.replace(/(const BUTTON_NAMES_MAP = \{[\s\S]*?\};\s*)/, `$1\n${actionTablesCode}\n`);

// 3. Update useROV extraction in SettingsView component
content = content.replace(
  /updateJoystickConfig,\s*addLog,/,
  `updateJoystickConfig,
    keyboardConfig,
    updateKeyboardConfig,
    addLog,`
);

// 4. Add controlDevice, rebindTarget, kbForm, rebinding effects
const newHooksCode = `
  // Control Device Switcher: 'gamepad' | 'keyboard'
  const [controlDevice, setControlDevice] = useState('gamepad');

  // Interactive Rebind Target: null | { type: 'gamepad' | 'keyboard', actionKey: string, slot: 'primary' | 'secondary' }
  const [rebindTarget, setRebindTarget] = useState(null);

  // Keyboard Form State
  const [kbForm, setKbForm] = useState(() => ({
    enabled: keyboardConfig?.enabled ?? true,
    bindings: {
      ...DEFAULT_KEYBOARD_CONFIG.bindings,
      ...(keyboardConfig?.bindings || {}),
    },
  }));

  useEffect(() => {
    if (keyboardConfig) {
      setKbForm({
        enabled: keyboardConfig.enabled ?? true,
        bindings: {
          ...DEFAULT_KEYBOARD_CONFIG.bindings,
          ...(keyboardConfig.bindings || {}),
        },
      });
    }
  }, [keyboardConfig]);

  // Global ESC key listener to cancel rebinding, and Keyboard Key Capture
  useEffect(() => {
    if (!rebindTarget) return;

    const handleKeyDown = (e) => {
      // ESC key cancels rebinding
      if (e.key === 'Escape' || e.code === 'Escape') {
        e.preventDefault();
        e.stopPropagation();
        setRebindTarget(null);
        return;
      }

      if (rebindTarget.type === 'keyboard') {
        e.preventDefault();
        e.stopPropagation();
        const code = e.code;
        setKbForm((prev) => ({
          ...prev,
          bindings: {
            ...prev.bindings,
            [rebindTarget.actionKey]: {
              ...(prev.bindings[rebindTarget.actionKey] || {}),
              [rebindTarget.slot]: code,
            },
          },
        }));
        setRebindTarget(null);
      }
    };

    window.addEventListener('keydown', handleKeyDown, true);
    return () => {
      window.removeEventListener('keydown', handleKeyDown, true);
    };
  }, [rebindTarget]);

  // Gamepad button polling for rebinding
  useEffect(() => {
    if (!rebindTarget || rebindTarget.type !== 'gamepad') return;

    let animId;
    const initialPressed = new Set();
    const gamepads = navigator.getGamepads ? navigator.getGamepads() : [];
    const gp = Array.from(gamepads || []).find((g) => g !== null && g !== undefined);
    if (gp) {
      for (let b = 0; b < gp.buttons.length; b++) {
        const btn = gp.buttons[b];
        if (btn && (btn.pressed || (typeof btn.value === 'number' && btn.value > 0.4))) {
          initialPressed.add(b);
        }
      }
    }

    const checkGpPress = () => {
      const gps = navigator.getGamepads ? navigator.getGamepads() : [];
      const activeGp = Array.from(gps || []).find((g) => g !== null && g !== undefined);
      if (activeGp) {
        for (let b = 0; b < activeGp.buttons.length; b++) {
          if (initialPressed.has(b)) {
            const btn = activeGp.buttons[b];
            if (!btn || (!btn.pressed && btn.value <= 0.2)) {
              initialPressed.delete(b);
            }
            continue;
          }
          const btn = activeGp.buttons[b];
          if (btn && (btn.pressed || (typeof btn.value === 'number' && btn.value > 0.45))) {
            setJoyForm((prev) => {
              const current = prev.buttons[rebindTarget.actionKey] || {};
              return {
                ...prev,
                buttons: {
                  ...prev.buttons,
                  [rebindTarget.actionKey]: {
                    ...current,
                    [rebindTarget.slot === 'primary' ? 'button' : 'secondaryButton']: b,
                  },
                },
              };
            });
            setRebindTarget(null);
            return;
          }
        }
      }
      animId = requestAnimationFrame(checkGpPress);
    };

    animId = requestAnimationFrame(checkGpPress);
    return () => {
      if (animId) cancelAnimationFrame(animId);
    };
  }, [rebindTarget]);

  const handleClearKeybind = (device, actionKey, slot, e) => {
    if (e) e.stopPropagation();
    if (device === 'keyboard') {
      setKbForm((prev) => ({
        ...prev,
        bindings: {
          ...prev.bindings,
          [actionKey]: {
            ...(prev.bindings[actionKey] || {}),
            [slot]: null,
          },
        },
      }));
    } else {
      setJoyForm((prev) => ({
        ...prev,
        buttons: {
          ...prev.buttons,
          [actionKey]: {
            ...(prev.buttons[actionKey] || {}),
            [slot === 'primary' ? 'button' : 'secondaryButton']: null,
          },
        },
      }));
    }
  };
`;

content = content.replace(/(const \[detectTarget, setDetectTarget\] = useState\(null\);)/, `$1\n${newHooksCode}`);

// 5. Update handleSaveAndApply & handleResetDefaults
content = content.replace(
  /updateJoystickConfig\(joyForm\);/,
  `updateJoystickConfig(joyForm);
    updateKeyboardConfig(kbForm);`
);

content = content.replace(
  /setJoyForm\(\{[\s\S]*?buttons: \{ \.\.\.DEFAULT_JOYSTICK_CONFIG\.buttons \},\s*\}\);/,
  `setJoyForm({
        deadzone: DEFAULT_JOYSTICK_CONFIG.deadzone,
        speedMultiplier: DEFAULT_JOYSTICK_CONFIG.speedMultiplier,
        axes: { ...DEFAULT_JOYSTICK_CONFIG.axes },
        buttons: { ...DEFAULT_JOYSTICK_CONFIG.buttons },
      });
      setKbForm({
        ...DEFAULT_KEYBOARD_CONFIG,
        bindings: { ...DEFAULT_KEYBOARD_CONFIG.bindings },
      });`
);

// 6. Replace the entire Controls tab section ({activeSubTab === 'joystick' && ( ... )})
const newControlsTabSection = `{/* TAB 1: JOYSTICK & CONTROL MAPPING */}
      {activeSubTab === 'joystick' && (
        <div className="settings-controls-direct-layout">
          {/* Top Switcher Bar */}
          <div className="controls-nav-bar">
            <div className="controls-nav-title-group">
              <Sliders size={18} className="text-cyan" />
              <div>
                <span className="controls-main-title">PILOT CONTROL & INPUT BINDINGS</span>
                <span className="controls-main-sub">
                  Configure primary & secondary keybindings for physical gamepads and keyboard control.
                </span>
              </div>
            </div>

            <div className="device-switcher-pill-group">
              <button
                type="button"
                className={\`device-switch-pill \${controlDevice === 'gamepad' ? 'active' : ''}\`}
                onClick={() => { setControlDevice('gamepad'); setRebindTarget(null); }}
              >
                <Gamepad2 size={15} />
                <span>GAMEPAD / JOYSTICK</span>
              </button>

              <button
                type="button"
                className={\`device-switch-pill \${controlDevice === 'keyboard' ? 'active' : ''}\`}
                onClick={() => { setControlDevice('keyboard'); setRebindTarget(null); }}
              >
                <Keyboard size={15} />
                <span>KEYBOARD MAPPING</span>
              </button>
            </div>
          </div>

          {/* ACTIVE DEVICE SECTION */}
          {controlDevice === 'gamepad' ? (
            <>
              {/* Motion Axis Mapping (Analog Sticks) - Direct Section */}
              <div className="direct-settings-section">
                <div className="direct-section-header">
                  <div className="section-title-wrap">
                    <Compass size={16} className="text-cyan" />
                    <span className="direct-section-title">MOTION AXIS MAPPING (ANALOG STICKS)</span>
                  </div>
                  <span className="direct-section-tag">4 AXES</span>
                </div>

                <div className="mapping-table direct-axis-table">
                  {/* Surge */}
                  <div className="mapping-row direct-mapping-row">
                    <div className="channel-info">
                      <span className="channel-title">SURGE (Forward / Reverse)</span>
                    </div>
                    <div className="channel-controls">
                      <select
                        className="config-select"
                        value={joyForm.axes.surge.axis}
                        onChange={(e) =>
                          setJoyForm({
                            ...joyForm,
                            axes: {
                              ...joyForm.axes,
                              surge: { ...joyForm.axes.surge, axis: parseInt(e.target.value) },
                            },
                          })
                        }
                      >
                        {AXIS_OPTIONS.map((opt) => (
                          <option key={opt.value} value={opt.value}>
                            {opt.label}
                          </option>
                        ))}
                      </select>
                      <label className="invert-toggle" title="Reverse stick direction">
                        <input
                          type="checkbox"
                          checked={joyForm.axes.surge.inverted}
                          onChange={(e) =>
                            setJoyForm({
                              ...joyForm,
                              axes: {
                                ...joyForm.axes,
                                surge: { ...joyForm.axes.surge, inverted: e.target.checked },
                              },
                            })
                          }
                        />
                        <span>Invert</span>
                      </label>
                      <button
                        type="button"
                        className={\`detect-input-btn \${detectTarget?.key === 'surge' ? 'detecting' : ''}\`}
                        onClick={() => {
                          if (detectTarget?.key === 'surge') setDetectTarget(null);
                          else setDetectTarget({ type: 'axis', key: 'surge' });
                        }}
                      >
                        {detectTarget?.key === 'surge' ? 'Move stick...' : 'Detect'}
                      </button>
                    </div>
                  </div>

                  {/* Sway */}
                  <div className="mapping-row direct-mapping-row">
                    <div className="channel-info">
                      <span className="channel-title">SWAY / STRAFE (Lateral Left / Right)</span>
                    </div>
                    <div className="channel-controls">
                      <select
                        className="config-select"
                        value={joyForm.axes.sway.axis}
                        onChange={(e) =>
                          setJoyForm({
                            ...joyForm,
                            axes: {
                              ...joyForm.axes,
                              sway: { ...joyForm.axes.sway, axis: parseInt(e.target.value) },
                            },
                          })
                        }
                      >
                        {AXIS_OPTIONS.map((opt) => (
                          <option key={opt.value} value={opt.value}>
                            {opt.label}
                          </option>
                        ))}
                      </select>
                      <label className="invert-toggle" title="Reverse stick direction">
                        <input
                          type="checkbox"
                          checked={joyForm.axes.sway.inverted}
                          onChange={(e) =>
                            setJoyForm({
                              ...joyForm,
                              axes: {
                                ...joyForm.axes,
                                sway: { ...joyForm.axes.sway, inverted: e.target.checked },
                              },
                            })
                          }
                        />
                        <span>Invert</span>
                      </label>
                      <button
                        type="button"
                        className={\`detect-input-btn \${detectTarget?.key === 'sway' ? 'detecting' : ''}\`}
                        onClick={() => {
                          if (detectTarget?.key === 'sway') setDetectTarget(null);
                          else setDetectTarget({ type: 'axis', key: 'sway' });
                        }}
                      >
                        {detectTarget?.key === 'sway' ? 'Move stick...' : 'Detect'}
                      </button>
                    </div>
                  </div>

                  {/* Yaw */}
                  <div className="mapping-row direct-mapping-row">
                    <div className="channel-info">
                      <span className="channel-title">YAW / ROTATION (Turn Heading Left / Right)</span>
                    </div>
                    <div className="channel-controls">
                      <select
                        className="config-select"
                        value={joyForm.axes.yaw.axis}
                        onChange={(e) =>
                          setJoyForm({
                            ...joyForm,
                            axes: {
                              ...joyForm.axes,
                              yaw: { ...joyForm.axes.yaw, axis: parseInt(e.target.value) },
                            },
                          })
                        }
                      >
                        {AXIS_OPTIONS.map((opt) => (
                          <option key={opt.value} value={opt.value}>
                            {opt.label}
                          </option>
                        ))}
                      </select>
                      <label className="invert-toggle" title="Reverse stick direction">
                        <input
                          type="checkbox"
                          checked={joyForm.axes.yaw.inverted}
                          onChange={(e) =>
                            setJoyForm({
                              ...joyForm,
                              axes: {
                                ...joyForm.axes,
                                yaw: { ...joyForm.axes.yaw, inverted: e.target.checked },
                              },
                            })
                          }
                        />
                        <span>Invert</span>
                      </label>
                      <button
                        type="button"
                        className={\`detect-input-btn \${detectTarget?.key === 'yaw' ? 'detecting' : ''}\`}
                        onClick={() => {
                          if (detectTarget?.key === 'yaw') setDetectTarget(null);
                          else setDetectTarget({ type: 'axis', key: 'yaw' });
                        }}
                      >
                        {detectTarget?.key === 'yaw' ? 'Move stick...' : 'Detect'}
                      </button>
                    </div>
                  </div>

                  {/* Heave */}
                  <div className="mapping-row direct-mapping-row">
                    <div className="channel-info">
                      <span className="channel-title">HEAVE / VERTICAL (Ascend / Descend)</span>
                    </div>
                    <div className="channel-controls">
                      <select
                        className="config-select"
                        value={joyForm.axes.heave.axis}
                        onChange={(e) =>
                          setJoyForm({
                            ...joyForm,
                            axes: {
                              ...joyForm.axes,
                              heave: { ...joyForm.axes.heave, axis: parseInt(e.target.value) },
                            },
                          })
                        }
                      >
                        {AXIS_OPTIONS.map((opt) => (
                          <option key={opt.value} value={opt.value}>
                            {opt.label}
                          </option>
                        ))}
                      </select>
                      <label className="invert-toggle" title="Reverse stick direction">
                        <input
                          type="checkbox"
                          checked={joyForm.axes.heave.inverted}
                          onChange={(e) =>
                            setJoyForm({
                              ...joyForm,
                              axes: {
                                ...joyForm.axes,
                                heave: { ...joyForm.axes.heave, inverted: e.target.checked },
                              },
                            })
                          }
                        />
                        <span>Invert</span>
                      </label>
                      <button
                        type="button"
                        className={\`detect-input-btn \${detectTarget?.key === 'heave' ? 'detecting' : ''}\`}
                        onClick={() => {
                          if (detectTarget?.key === 'heave') setDetectTarget(null);
                          else setDetectTarget({ type: 'axis', key: 'heave' });
                        }}
                      >
                        {detectTarget?.key === 'heave' ? 'Move stick...' : 'Detect'}
                      </button>
                    </div>
                  </div>
                </div>
              </div>

              {/* Gamepad 3-Column Button Mapping Table */}
              <div className="direct-settings-section">
                <div className="direct-section-header">
                  <div className="section-title-wrap">
                    <Sliders size={16} className="text-cyan" />
                    <span className="direct-section-title">GAMEPAD BUTTON MAPPING</span>
                  </div>
                  {rebindTarget?.type === 'gamepad' ? (
                    <div className="rebind-prompt-tag pulse">
                      <span>PRESS CONTROLLER BUTTON (ESC TO CANCEL)</span>
                    </div>
                  ) : (
                    <span className="direct-section-tag">CLICK CELL TO REBIND • ESC TO CANCEL</span>
                  )}
                </div>

                <div className="mapping-table-3col-wrapper">
                  <table className="mapping-table-3col">
                    <thead>
                      <tr>
                        <th className="th-action">ACTION</th>
                        <th className="th-button">PRIMARY BUTTON</th>
                        <th className="th-button">SECONDARY BUTTON</th>
                      </tr>
                    </thead>
                    <tbody>
                      {GAMEPAD_ACTIONS.map((item) => {
                        const btnConf = joyForm.buttons?.[item.key] || {};
                        const primaryBtn = typeof btnConf.button === 'number' && btnConf.button >= 0 ? btnConf.button : null;
                        const secondaryBtn = typeof btnConf.secondaryButton === 'number' && btnConf.secondaryButton >= 0 ? btnConf.secondaryButton : null;

                        const isListeningPrimary = rebindTarget?.type === 'gamepad' && rebindTarget?.actionKey === item.key && rebindTarget?.slot === 'primary';
                        const isListeningSecondary = rebindTarget?.type === 'gamepad' && rebindTarget?.actionKey === item.key && rebindTarget?.slot === 'secondary';

                        return (
                          <tr key={item.key} className="table-row-mapping">
                            <td className="td-action">
                              <span className="action-name-text">{item.name}</span>
                            </td>

                            {/* Primary Button */}
                            <td className="td-button">
                              <button
                                type="button"
                                className={\`keybind-cell-btn \${isListeningPrimary ? 'listening' : ''} \${primaryBtn === null ? 'empty' : ''}\`}
                                onClick={() => {
                                  if (isListeningPrimary) setRebindTarget(null);
                                  else setRebindTarget({ type: 'gamepad', actionKey: item.key, slot: 'primary' });
                                }}
                              >
                                {isListeningPrimary ? (
                                  <span className="listening-prompt">
                                    <span className="pulse-dot"></span>
                                    <span>Press button... (ESC to cancel)</span>
                                  </span>
                                ) : (
                                  <>
                                    <span className="keybind-val-badge">
                                      {formatGamepadButton(primaryBtn) || '—'}
                                    </span>
                                    {primaryBtn !== null && (
                                      <span
                                        className="clear-keybind-btn"
                                        title="Clear primary button"
                                        onClick={(e) => handleClearKeybind('gamepad', item.key, 'primary', e)}
                                      >
                                        <X size={12} />
                                      </span>
                                    )}
                                  </>
                                )}
                              </button>
                            </td>

                            {/* Secondary Button */}
                            <td className="td-button">
                              <button
                                type="button"
                                className={\`keybind-cell-btn \${isListeningSecondary ? 'listening' : ''} \${secondaryBtn === null ? 'empty' : ''}\`}
                                onClick={() => {
                                  if (isListeningSecondary) setRebindTarget(null);
                                  else setRebindTarget({ type: 'gamepad', actionKey: item.key, slot: 'secondary' });
                                }}
                              >
                                {isListeningSecondary ? (
                                  <span className="listening-prompt">
                                    <span className="pulse-dot"></span>
                                    <span>Press button... (ESC to cancel)</span>
                                  </span>
                                ) : (
                                  <>
                                    <span className="keybind-val-badge">
                                      {formatGamepadButton(secondaryBtn) || '—'}
                                    </span>
                                    {secondaryBtn !== null && (
                                      <span
                                        className="clear-keybind-btn"
                                        title="Clear secondary button"
                                        onClick={(e) => handleClearKeybind('gamepad', item.key, 'secondary', e)}
                                      >
                                        <X size={12} />
                                      </span>
                                    )}
                                  </>
                                )}
                              </button>
                            </td>
                          </tr>
                        );
                      })}
                    </tbody>
                  </table>
                </div>
              </div>
            </>
          ) : (
            <>
              {/* Keyboard Keymapping Table - Direct Section */}
              <div className="direct-settings-section">
                <div className="direct-section-header">
                  <div className="section-title-wrap">
                    <Keyboard size={16} className="text-cyan" />
                    <span className="direct-section-title">KEYBOARD CONTROL MAPPING</span>
                  </div>
                  {rebindTarget?.type === 'keyboard' ? (
                    <div className="rebind-prompt-tag pulse">
                      <span>PRESS ANY KEY (ESC TO CANCEL)</span>
                    </div>
                  ) : (
                    <span className="direct-section-tag">CLICK CELL TO REBIND • ESC TO CANCEL</span>
                  )}
                </div>

                <div className="mapping-table-3col-wrapper">
                  <table className="mapping-table-3col">
                    <thead>
                      <tr>
                        <th className="th-action">ACTION</th>
                        <th className="th-button">PRIMARY KEY</th>
                        <th className="th-button">SECONDARY KEY</th>
                      </tr>
                    </thead>
                    <tbody>
                      {KEYBOARD_ACTIONS.map((item) => {
                        const bindConf = kbForm.bindings?.[item.key] || {};
                        const primaryKey = bindConf.primary || null;
                        const secondaryKey = bindConf.secondary || null;

                        const isListeningPrimary = rebindTarget?.type === 'keyboard' && rebindTarget?.actionKey === item.key && rebindTarget?.slot === 'primary';
                        const isListeningSecondary = rebindTarget?.type === 'keyboard' && rebindTarget?.actionKey === item.key && rebindTarget?.slot === 'secondary';

                        return (
                          <tr key={item.key} className="table-row-mapping">
                            <td className="td-action">
                              <span className="action-name-text">{item.name}</span>
                            </td>

                            {/* Primary Key */}
                            <td className="td-button">
                              <button
                                type="button"
                                className={\`keybind-cell-btn \${isListeningPrimary ? 'listening' : ''} \${!primaryKey ? 'empty' : ''}\`}
                                onClick={() => {
                                  if (isListeningPrimary) setRebindTarget(null);
                                  else setRebindTarget({ type: 'keyboard', actionKey: item.key, slot: 'primary' });
                                }}
                              >
                                {isListeningPrimary ? (
                                  <span className="listening-prompt">
                                    <span className="pulse-dot"></span>
                                    <span>Press key... (ESC to cancel)</span>
                                  </span>
                                ) : (
                                  <>
                                    <span className="keybind-val-badge keyboard-key-badge">
                                      {formatKeyName(primaryKey) || '—'}
                                    </span>
                                    {primaryKey && (
                                      <span
                                        className="clear-keybind-btn"
                                        title="Clear primary key"
                                        onClick={(e) => handleClearKeybind('keyboard', item.key, 'primary', e)}
                                      >
                                        <X size={12} />
                                      </span>
                                    )}
                                  </>
                                )}
                              </button>
                            </td>

                            {/* Secondary Key */}
                            <td className="td-button">
                              <button
                                type="button"
                                className={\`keybind-cell-btn \${isListeningSecondary ? 'listening' : ''} \${!secondaryKey ? 'empty' : ''}\`}
                                onClick={() => {
                                  if (isListeningSecondary) setRebindTarget(null);
                                  else setRebindTarget({ type: 'keyboard', actionKey: item.key, slot: 'secondary' });
                                }}
                              >
                                {isListeningSecondary ? (
                                  <span className="listening-prompt">
                                    <span className="pulse-dot"></span>
                                    <span>Press key... (ESC to cancel)</span>
                                  </span>
                                ) : (
                                  <>
                                    <span className="keybind-val-badge keyboard-key-badge">
                                      {formatKeyName(secondaryKey) || '—'}
                                    </span>
                                    {secondaryKey && (
                                      <span
                                        className="clear-keybind-btn"
                                        title="Clear secondary key"
                                        onClick={(e) => handleClearKeybind('keyboard', item.key, 'secondary', e)}
                                      >
                                        <X size={12} />
                                      </span>
                                    )}
                                  </>
                                )}
                              </button>
                            </td>
                          </tr>
                        );
                      })}
                    </tbody>
                  </table>
                </div>
              </div>
            </>
          )}

          {/* BOTTOM SECTIONS */}
          {/* Section 1: ANALOG CALIBRATION & SENSITIVITY */}
          <div className="direct-settings-section">
            <div className="direct-section-header">
              <div className="section-title-wrap">
                <Sliders size={16} className="text-cyan" />
                <span className="direct-section-title">ANALOG CALIBRATION & SENSITIVITY</span>
              </div>
            </div>

            <div className="tuning-fields-list direct-tuning-list">
              {/* Deadzone Slider */}
              <div className="setting-field-group">
                <div className="field-label-row">
                  <div>
                    <span className="field-label">ANALOG DEADZONE (NEUTRAL THRESHOLD)</span>
                    <p className="field-sub">Prevents motor jitter/drift when sticks are in neutral center position.</p>
                  </div>
                  <span className="field-value-badge telemetry-num">
                    {(joyForm.deadzone * 100).toFixed(0)}% ({joyForm.deadzone.toFixed(2)})
                  </span>
                </div>
                <div className="slider-row">
                  <span className="slider-limit">1%</span>
                  <input
                    type="range"
                    min="0.01"
                    max="0.30"
                    step="0.01"
                    value={joyForm.deadzone}
                    onChange={(e) => setJoyForm({ ...joyForm, deadzone: parseFloat(e.target.value) })}
                    className="tactical-slider"
                  />
                  <span className="slider-limit">30%</span>
                </div>
              </div>

              {/* Speed Multiplier */}
              <div className="setting-field-group">
                <div className="field-label-row">
                  <div>
                    <span className="field-label">SPEED MULTIPLIER / MANEUVER SENSITIVITY</span>
                    <p className="field-sub">Scales thrust output sent to ROV thrusters for both gamepad and keyboard navigation.</p>
                  </div>
                  <span className="field-value-badge telemetry-num">
                    {(joyForm.speedMultiplier * 100).toFixed(0)}% ({joyForm.speedMultiplier.toFixed(2)}x)
                  </span>
                </div>
                <div className="slider-row">
                  <span className="slider-limit">20%</span>
                  <input
                    type="range"
                    min="0.2"
                    max="2.0"
                    step="0.05"
                    value={joyForm.speedMultiplier}
                    onChange={(e) => setJoyForm({ ...joyForm, speedMultiplier: parseFloat(e.target.value) })}
                    className="tactical-slider"
                  />
                  <span className="slider-limit">200%</span>
                </div>
              </div>
            </div>
          </div>

          {/* Section 2: CONTROLLER STATUS & LIVE INPUT DIAGNOSTICS */}
          <div className="direct-settings-section">
            <div className="direct-section-header">
              <div className="section-title-wrap">
                <Activity size={16} className="text-cyan" />
                <span className="direct-section-title">CONTROLLER STATUS & LIVE INPUT DIAGNOSTICS</span>
              </div>
              <span className={\`status-pill \${gamepad.connected ? 'connected' : 'disconnected'}\`}>
                {gamepad.connected ? 'CONNECTED' : 'NOT DETECTED'}
              </span>
            </div>

            <div className="gamepad-info-bar">
              <div className="gp-name-col">
                <span className="info-label">GAMEPAD IDENTIFIER</span>
                <span className="gp-name-text">{gamepad.id}</span>
              </div>
              {!gamepad.connected && (
                <div className="gp-hint-badge">
                  <Info size={14} />
                  <span>Connect a USB/Bluetooth controller, then move an analog stick or press a button to activate the Web Gamepad API.</span>
                </div>
              )}
            </div>

            {/* Live Axis Visualizer */}
            <div className="live-diagnostic-section">
              <div className="diag-heading">
                <span>REAL-TIME ANALOG AXIS RESPONSE (RAW & DEADZONE):</span>
              </div>
              <div className="axes-diag-grid">
                {[0, 1, 2, 3].map((axIdx) => {
                  const rawVal = gamepad.rawAxes && gamepad.rawAxes[axIdx] !== undefined ? gamepad.rawAxes[axIdx] : 0;
                  const isPastDeadzone = Math.abs(rawVal) >= joyForm.deadzone;
                  const percent = Math.min(100, Math.max(0, ((rawVal + 1) / 2) * 100));

                  return (
                    <div key={axIdx} className="axis-meter-card">
                      <div className="meter-label-row">
                        <span className="m-idx">AXIS {axIdx}</span>
                        <span className={\`m-val telemetry-num \${isPastDeadzone ? 'active' : ''}\`}>
                          {rawVal >= 0 ? \`+\${rawVal.toFixed(2)}\` : rawVal.toFixed(2)}
                        </span>
                      </div>
                      <div className="meter-track">
                        <div className="meter-center-mark" />
                        <div
                          className="meter-deadzone-range"
                          style={{
                            left: \`\${(0.5 - joyForm.deadzone / 2) * 100}%\`,
                            width: \`\${joyForm.deadzone * 100}%\`,
                          }}
                          title={\`Deadzone: ±\${joyForm.deadzone.toFixed(2)}\`}
                        />
                        <div
                          className={\`meter-indicator \${isPastDeadzone ? 'moving' : ''}\`}
                          style={{ left: \`\${percent}%\` }}
                        />
                      </div>
                    </div>
                  );
                })}
              </div>

              {/* Live Buttons Diagnostics */}
              <div className="diag-heading" style={{ marginTop: '16px' }}>
                <span>PHYSICAL BUTTON STATUS (PRESS BUTTON ON CONTROLLER TO TEST):</span>
              </div>
              <div className="buttons-live-grid">
                {Array.from({ length: 16 }).map((_, bIdx) => {
                  const isPressed = gamepad.rawButtons && gamepad.rawButtons[bIdx];
                  const label = BUTTON_NAMES_MAP[bIdx] || \`B\${bIdx}\`;
                  return (
                    <div
                      key={bIdx}
                      className={\`btn-pill-diagnostic \${isPressed ? 'pressed' : ''}\`}
                      title={\`Button Index: \${bIdx}\`}
                    >
                      <span className="b-num">{bIdx}</span>
                      <span className="b-name">{label}</span>
                    </div>
                  );
                })}
              </div>
            </div>
          </div>
        </div>
      )}`;

content = content.replace(
  /\{\/\* TAB 1: JOYSTICK & CONTROL MAPPING \*\/\}[\s\S]*?\{\/\* TAB 2: ROS2 & SERIAL BRIDGE NETWORK \*\/\}/,
  `${newControlsTabSection}\n\n      {/* TAB 2: ROS2 & SERIAL BRIDGE NETWORK */}`
);

fs.writeFileSync(targetFile, content, 'utf8');
console.log('Successfully updated SettingsView.jsx!');
