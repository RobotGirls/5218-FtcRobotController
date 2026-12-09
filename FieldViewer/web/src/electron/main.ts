import { app, BrowserWindow, dialog, ipcMain, shell } from 'electron';
import { spawn, type ChildProcess } from 'node:child_process';
import { appendFileSync, existsSync, mkdirSync } from 'node:fs';
import * as http from 'node:http';
import * as path from 'node:path';

// The window is the TypeScript UI; the simulation and robot link run in the Java backend
// (FieldViewer/src/main/java) so they use the exact same pure pursuit code as the robot.

const PORT = 5218;
const BACKEND_URL = `http://localhost:${PORT}`;

// dist/electron -> dist -> web -> FieldViewer -> repo root
const WEB_DIST = path.resolve(__dirname, '..');
const WEB_DIR = path.resolve(WEB_DIST, '..');
const FIELD_VIEWER_DIR = path.resolve(__dirname, '..', '..', '..');
const REPO_ROOT = path.resolve(FIELD_VIEWER_DIR, '..');
const WINDOWS = process.platform === 'win32';

let backend: ChildProcess | null = null;
let window: BrowserWindow | null = null;
const backendLog: string[] = [];
let quitting = false;
let starting: Promise<void> | null = null;
let recentRestarts: number[] = [];
/** True while Reload stops the backend, so its exit isn't reported as a crash. */
let stoppingOnPurpose = false;

// everything the backend prints (and why it stopped) also goes here, for debugging
const LOG_FILE = path.join(FIELD_VIEWER_DIR, 'build', 'fieldviewer-backend.log');

function log(line: string): void {
  backendLog.push(line);
  if (backendLog.length > 40) backendLog.shift();
  console.log(`[backend] ${line}`);
  try {
    mkdirSync(path.dirname(LOG_FILE), { recursive: true });
    appendFileSync(LOG_FILE, `${new Date().toISOString()} ${line}\n`);
  } catch {
    // logging must never take the app down
  }
}

function ping(): Promise<boolean> {
  return new Promise((resolve) => {
    const request = http.get(`${BACKEND_URL}/api/health`, (response) => {
      response.resume();
      resolve(response.statusCode === 200);
    });
    request.on('error', () => resolve(false));
    request.setTimeout(1000, () => {
      request.destroy();
      resolve(false);
    });
  });
}

/** Runs a command, logging its output; `lines`, if given, also collects every line it prints. */
function run(command: string, args: string[], cwd: string, lines?: string[]): ChildProcess {
  const child = spawn(command, args, { cwd, shell: WINDOWS, env: process.env });
  const remember = (data: Buffer) => {
    for (const line of data.toString().split(/\r?\n/)) {
      if (line.trim()) {
        log(line);
        lines?.push(line);
      }
    }
  };
  child.stdout?.on('data', remember);
  child.stderr?.on('data', remember);
  return child;
}

function waitForExit(child: ChildProcess): Promise<number> {
  return new Promise((resolve) => child.on('exit', (code) => resolve(code ?? 1)));
}

async function waitForBackend(timeoutMs: number): Promise<boolean> {
  const start = Date.now();
  while (Date.now() - start < timeoutMs) {
    if (await ping()) return true;
    if (backend && backend.exitCode !== null) return false;
    await new Promise((r) => setTimeout(r, 300));
  }
  return false;
}

const SCRIPT = path.join(FIELD_VIEWER_DIR, 'build', 'install', 'FieldViewer', 'bin', WINDOWS ? 'FieldViewer.bat' : 'FieldViewer');

/**
 * Uses a backend that's already running, or builds the Java side with Gradle and starts it.
 * Safe to call again at any time; only one start runs at once.
 */
function ensureBackend(build: boolean, showProgress: boolean): Promise<void> {
  if (!starting) {
    starting = startBackend(build, showProgress).finally(() => {
      starting = null;
    });
  }
  return starting;
}

async function startBackend(build: boolean, showProgress: boolean): Promise<void> {
  if (await ping()) {
    return; // e.g. started with ./gradlew :FieldViewer:run
  }
  if (build || !existsSync(SCRIPT)) {
    if (showProgress) setStatus('Building the simulator…');
    if (!(await buildJava())) {
      throw new Error('Gradle build failed');
    }
  }

  if (showProgress) setStatus('Starting the simulator…');
  if (!existsSync(SCRIPT)) {
    throw new Error(`missing ${SCRIPT}`);
  }
  const child = run(SCRIPT, ['--no-browser', '--port', String(PORT), '--web-root', WEB_DIST], FIELD_VIEWER_DIR);
  backend = child;
  child.on('exit', (code, signal) => {
    if (!quitting && !stoppingOnPurpose) {
      log(`backend stopped unexpectedly (exit code ${code}, signal ${signal}); restarting`);
    }
  });
  if (!(await waitForBackend(60_000))) {
    throw new Error('the Java backend did not start');
  }
}

/** Keeps the backend alive: if it stops answering, start a new one (the page reconnects on its own). */
function superviseBackend(): void {
  setInterval(async () => {
    if (quitting || starting || await ping()) {
      return;
    }
    if (backend && backend.exitCode === null && backend.signalCode === null) {
      return; // ours is still alive, maybe just busy
    }
    const now = Date.now();
    recentRestarts = recentRestarts.filter((t) => now - t < 60_000);
    if (recentRestarts.length >= 5) {
      return; // something is badly wrong; the page shows the error, don't loop forever
    }
    recentRestarts.push(now);
    ensureBackend(false, false).catch((e) => log(`restart failed: ${(e as Error).message}`));
  }, 3000);
}

/** Builds the Java backend (and the routes in PurePursuit) with Gradle. `lines` collects its output. */
async function buildJava(lines?: string[]): Promise<boolean> {
  // Full path: cmd.exe skips the current folder when NoDefaultCurrentDirectoryInExePath is set.
  const gradlew = WINDOWS ? `"${path.join(REPO_ROOT, 'gradlew.bat')}"` : './gradlew';
  const gradle = run(gradlew, [':FieldViewer:installDist', '-q', '--console=plain'], REPO_ROOT, lines);
  return (await waitForExit(gradle)) === 0;
}

function killTree(child: ChildProcess): void {
  if (WINDOWS && child.pid) {
    // the backend runs under cmd.exe (shell: true), so kill java with it
    spawn('taskkill', ['/pid', String(child.pid), '/T', '/F']);
  } else {
    child.kill();
  }
}

/** Stops the backend this window started and waits until the port is free again. */
async function stopOurBackend(): Promise<void> {
  const child = backend;
  backend = null;
  if (child && child.exitCode === null && child.signalCode === null) {
    const exited = waitForExit(child);
    killTree(child);
    await exited;
  }
  for (let i = 0; i < 25 && await ping(); i++) {
    await new Promise((r) => setTimeout(r, 200));
  }
}

/**
 * The Reload button: rebuilds the UI and the Java side from the files on disk (so route edits
 * saved in Android Studio show up) and restarts the backend, without closing the window.
 * Gradle compiles before it copies anything, so a compile error leaves the last working build
 * in place and that one is started again.
 */
async function reloadWithLatestCode(): Promise<{ ok: boolean; message?: string }> {
  const win = window;
  if (!win) return { ok: false };
  if (starting) return { ok: false, message: 'FieldViewer is already starting. Try again in a moment.' };
  if (!backend) {
    return {
      ok: false,
      message: 'This simulator was started outside the window (./gradlew :FieldViewer:run). '
        + 'Stop it there and start it again to load new code.',
    };
  }

  const gradleLines: string[] = [];
  let built = false;
  const reload = (async () => {
    await win.loadFile(path.join(WEB_DIST, 'loading.html'), { query: { status: 'Stopping the simulator…' } });
    stoppingOnPurpose = true;
    try {
      await stopOurBackend();
    } finally {
      stoppingOnPurpose = false;
    }

    setStatus('Building the window…');
    const npm = run(WINDOWS ? 'npm.cmd' : 'npm', ['run', 'build'], WEB_DIR);
    if ((await waitForExit(npm)) !== 0) {
      log('npm run build failed; keeping the window files that are there');
    }

    setStatus('Building the routes and simulator…');
    built = await buildJava(gradleLines);
    setStatus(built ? 'Starting the simulator…' : 'Build failed. Starting the last version that worked…');
    await startBackend(false, false);
  })();
  starting = reload.finally(() => {
    starting = null;
  });

  try {
    await starting;
    await win.loadURL(BACKEND_URL);
  } catch (e) {
    const message = `${(e as Error).message}\n\n${backendLog.slice(-15).join('\n')}`;
    await win.loadFile(path.join(WEB_DIST, 'loading.html'), { query: { error: message } });
    return { ok: false };
  }

  if (!built) {
    const errors = gradleLines.filter((line) => !/^\s*warning:|^WARNING:|^Note:/i.test(line)).slice(-25);
    await dialog.showMessageBox(win, {
      type: 'error',
      title: 'FieldViewer',
      message: "Couldn't build the latest code, so this is still the last version that worked.",
      detail: `Fix the error and press Reload again.\n\n${errors.join('\n')}`,
    });
  }
  return { ok: built };
}

function setStatus(text: string): void {
  void window?.webContents.executeJavaScript(
    `document.getElementById('status') && (document.getElementById('status').textContent = ${JSON.stringify(text)})`);
}

async function createWindow(): Promise<void> {
  window = new BrowserWindow({
    width: 1480,
    height: 920,
    minWidth: 1000,
    minHeight: 640,
    title: 'FieldViewer',
    backgroundColor: '#07090c',
    titleBarStyle: process.platform === 'darwin' ? 'hiddenInset' : 'default',
    autoHideMenuBar: true,
    webPreferences: {
      contextIsolation: true,
      nodeIntegration: false,
      sandbox: true,
      preload: path.join(__dirname, 'preload.js'),
    },
  });

  // links open in the real browser; the window itself only ever shows the local UI
  window.webContents.setWindowOpenHandler(({ url }) => {
    void shell.openExternal(url);
    return { action: 'deny' };
  });
  window.webContents.on('will-navigate', (event, url) => {
    if (!url.startsWith(BACKEND_URL) && !url.startsWith('file:')) {
      event.preventDefault();
    }
  });

  // if the page ever crashes, note why and bring it back instead of leaving a blank window
  window.webContents.on('render-process-gone', (_event, details) => {
    log(`window crashed (${details.reason}); reloading`);
    setTimeout(() => void window?.loadURL(BACKEND_URL), 500);
  });

  await window.loadFile(path.join(WEB_DIST, 'loading.html'));
  try {
    await ensureBackend(true, true);
    await window.loadURL(BACKEND_URL);
    superviseBackend();
  } catch (e) {
    const message = `${(e as Error).message}\n\n${backendLog.slice(-15).join('\n')}`;
    await window.loadFile(path.join(WEB_DIST, 'loading.html'), { query: { error: message } });
  }
}

function stopBackend(): void {
  quitting = true;
  if (backend && backend.exitCode === null) {
    killTree(backend);
  }
}

// only the FieldViewer page itself may ask for a reload
ipcMain.handle('fieldviewer:reload', (event) =>
  event.senderFrame?.url.startsWith(BACKEND_URL) ? reloadWithLatestCode() : { ok: false });

app.whenReady().then(createWindow).catch((e) => console.error(e));
app.on('window-all-closed', () => app.quit());
app.on('before-quit', stopBackend);
process.on('exit', stopBackend);
