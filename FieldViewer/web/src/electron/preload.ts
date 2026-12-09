// Gives the page one thing it can ask the Electron app for: Reload (rebuild and restart the
// backend). Written as a plain script with require, since sandboxed preloads aren't ES modules.
const { contextBridge, ipcRenderer } = require('electron') as typeof import('electron');

contextBridge.exposeInMainWorld('fieldViewer', {
  reload: (): Promise<{ ok: boolean; message?: string }> => ipcRenderer.invoke('fieldviewer:reload'),
});
