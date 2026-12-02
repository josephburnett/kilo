import { atom, read, update } from 'claude-code'
import type { Register } from 'claude-code'

import type { Item } from '../types'

const PANE = 'waiting'
const TITLE = 'Waiting on you'
const TOOL = 'mcp__waiting-on-you__update'
const items = atom({ plugin: 'waiting-on-you', key: 'items' } as const, [], {
  shape: 'items-1',
})
const cwd = atom({ plugin: 'waiting-on-you', key: 'cwd' } as const, '')

const isItem = (v: unknown): v is Item =>
  typeof v === 'object' &&
  v !== null &&
  typeof (v as Item).id === 'number' &&
  typeof (v as Item).text === 'string'

const listing = (list: readonly Item[]) =>
  list.length === 0
    ? 'The list is empty.'
    : list.map(i => `#${i.id} [${i.kind}] ${i.text}`).join('\n')

export const register: Register = on => {
  on('session.start', async ($, e, next) => {
    const started = await next(e)
    await update($, cwd, () => started.cwd)
    const kept = await $.store.get(`items:${started.cwd}`)
    if (Array.isArray(kept)) await update($, items, () => kept.filter(isItem))

    await $.tool.register({
      name: 'update',
      description:
        "Keeps the 'Waiting on you' pane the user sees beside the chat: the open questions and the things only the user can do. Add an item when you ask the user something or need them to do something and carry on without the answer; resolve it by id as soon as they answer, do it, or it stops mattering. Each item is one short plain sentence that stands on its own. Returns the list as it now stands, with ids. Call with no arguments to read it.",
      inputSchema: {
        type: 'object',
        properties: {
          add: {
            type: 'array',
            description: 'Items to add.',
            items: {
              type: 'object',
              properties: {
                text: { type: 'string', description: 'One short sentence.' },
                kind: {
                  type: 'string',
                  enum: ['ask', 'do'],
                  description:
                    "'ask' = a question to answer; 'do' = something to do by hand.",
                },
              },
              required: ['text'],
            },
          },
          resolve: {
            type: 'array',
            description: 'Ids of items to remove.',
            items: { type: 'number' },
          },
        },
      },
      isDeferred: false,
    })
    await $.command.register({
      name: 'waiting',
      description: "Show Claude's open questions for you in a pane",
    })
    void $.ui.open({ id: PANE, title: TITLE, columns: 38 })

    return started
  })

  on('command.run', { command: 'waiting' }, async $ => {
    await $.ui.open({ id: PANE, title: TITLE, columns: 38 })
    const list = await read($, items)

    return { text: `${list.length} waiting on you.` }
  })

  on('tool.run', { tool: TOOL }, async ($, e) => {
    const input = e as unknown as { add?: unknown; resolve?: unknown }
    const gone = new Set(
      Array.isArray(input.resolve) ? input.resolve.map(Number) : [],
    )
    const added = (Array.isArray(input.add) ? input.add : [])
      .map(a => a as { text?: unknown; kind?: unknown })
      .filter(a => typeof a.text === 'string' && a.text.trim() !== '')
    const since = new Date().toISOString().slice(0, 10)
    const list = await update($, items, old => {
      const kept = old.filter(i => !gone.has(i.id))
      let id = old.reduce((m, i) => Math.max(m, i.id), 0)

      return [
        ...kept,
        ...added.map(a => ({
          id: ++id,
          text: String(a.text).trim(),
          kind: a.kind === 'do' ? ('do' as const) : ('ask' as const),
          since,
        })),
      ]
    })
    const now = await read($, items)
    await $.store.set(`items:${await read($, cwd)}`, now)
    $.ui.status(now.length > 0 ? `${now.length} waiting on you` : undefined)
    void list

    return { result: listing(now) }
  })

  on('ui.render', { component: 'Pane', requestId: PANE }, async ($, e) => {
    const { Box, Text } = $.ui.resolve(e)
    const list = await read($, items)
    const asks = list.filter(i => i.kind === 'ask')
    const dos = list.filter(i => i.kind === 'do')
    const group = (title: string, of: readonly Item[]) =>
      of.length > 0 && (
        <Box flexDirection="column" marginBottom={1}>
          <Text bold underline>
            {title}
          </Text>
          {of.map(i => (
            <Box flexDirection="row" marginTop={1}>
              <Box width={4} flexShrink={0}>
                <Text bold color="cyan">
                  {i.id}.
                </Text>
              </Box>
              <Box flexDirection="column" flexGrow={1} flexShrink={1}>
                <Text>{i.text}</Text>
                <Text dimColor>since {i.since.slice(5)}</Text>
              </Box>
            </Box>
          ))}
        </Box>
      )

    return (
      <Box flexDirection="column">
        {list.length === 0 && <Text dimColor>Nothing. Carry on.</Text>}
        {group('Questions', asks)}
        {group('To do by hand', dos)}
        {list.length > 0 && (
          <Text dimColor>Answer in the chat, by number if you like.</Text>
        )}
      </Box>
    )
  })
}
