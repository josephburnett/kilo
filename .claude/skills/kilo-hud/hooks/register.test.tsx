import { expect, test } from 'claude-code/testing'

const PLAN = "# P\n\n## The goal (fixed)\nThe goal itself.\n\n## What's next (kept current)\n- **Now:** the work.\n\n- [x] first (`make x`)\n- [>] second\n  - [ ] third\n\n## Other\n- [ ] not shown\n"

test('/hud opens the pane, and it shows the goal and the steps of the plan', async ($, on) => {
  on('command.register', () => ({ value: { command: 'kilo' } }))
  let opened = 0
  on('ui.open', () => {
    opened++
    return { value: { isPlaced: true } }
  })
  on('ui.status', () => ({ value: undefined }) as never)
  on('clock.every', () => ({ value: () => {} }) as never)
  on('clock.now', () => ({ value: 1000 }) as never)
  on('process.run', () => ({ value: { exitCode: 1, stdout: '', stderr: '' } }) as never)
  on('fs.read', () => ({ value: PLAN }) as never)
  on('session.start', (_, e) => ({ cwd: e.cwd }))
  await $.session.start({ cwd: '/', surface: 'terminal', isInteractive: true })
  expect(opened).toBe(0)
  await $.command.run({ command: 'hud', args: '', origin: { kind: 'person' }, presentation: 'terminal' } as never)
  expect(opened).toBe(1)
  const ui = await $.ui.mount({
    plugin: 'kilo-hud', component: 'Pane', requestId: 'kilo-hud', surface: 'terminal',
    props: { title: 'Kilo', isFocused: false, bodyColumns: 40, placement: 'dock', scroll: { offset: 0, bodyRows: 30 }, view: {} },
  })
  expect((await ui.find({ type: 'Text', text: /The goal itself/ }))?.text).toBe('The goal itself.')
  expect((await ui.find({ type: 'Text', text: /first/ }))?.text).toBe('first')
  expect((await ui.find({ type: 'Text', text: /second/ }))?.text).toBe('second')
  expect((await ui.find({ type: 'Text', text: /▶/ }))?.text).toBe('▶')
  expect(Boolean(await ui.find({ type: 'Text', text: /third/ }))).toBe(true)
  expect(Boolean(await ui.find({ type: 'Text', text: /not shown/ }))).toBe(false)
  await ui.unmount()
})
