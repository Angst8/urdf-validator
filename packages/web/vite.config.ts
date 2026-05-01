import { defineConfig } from 'vite'
import react from '@vitejs/plugin-react'
import path from 'path'

export default defineConfig({
  plugins: [react()],
  resolve: {
    alias: {
      // @py/report.py?raw  →  ../../core/urdf_validator/report.py
      '@py': path.resolve(__dirname, '../core/urdf_validator'),
    },
  },
  worker: {
    format: 'es',
  },
  optimizeDeps: {
    exclude: ['@monaco-editor/react'],
  },
  server: {
    port: 5174,
    headers: {
      // Required for SharedArrayBuffer (Pyodide uses it)
      'Cross-Origin-Opener-Policy': 'same-origin',
      'Cross-Origin-Embedder-Policy': 'require-corp',
    },
  },
  build: {
    target: 'es2020',
  },
})
