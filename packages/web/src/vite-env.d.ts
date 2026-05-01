/// <reference types="vite/client" />

// Allow importing Python source files as raw strings via ?raw suffix
declare module '*?raw' {
  const content: string
  export default content
}

// Allow importing CDN Pyodide as a module
declare module 'https://cdn.jsdelivr.net/pyodide/v0.25.0/full/pyodide.mjs' {
  export function loadPyodide(options: { indexURL: string }): Promise<any>
}
