export type Item = { id: number; text: string; kind: 'ask' | 'do'; since: string }

declare module 'claude-code' {
  interface PluginState {
    'waiting-on-you': { items: Shaped<Item[]>; cwd: string }
  }
}
