import { atom, read, update } from 'claude-code'
import type { EngineInterface, Register, Timer } from 'claude-code'

import type { Hud, PlanLine } from '../types'

const PANE = 'kilo-hud'
const POLL_MS = 20000
const PLAN = 'plans/steady-kilo.md'
const PLAN_MS = 3000

const EMPTY: Hud = {
  owner: 'unknown',
  ownerAt: 0,
  isFound: false,
  address: '',
  mindBuild: '',
  checkedAt: 0,
  mode: '',
  batteryMv: 0,
  firmware: '',
  statusAt: 0,
  statusError: '',
  repoHead: '',
}

const hud = atom({ plugin: 'kilo-hud', key: 'hud' } as const, EMPTY, {
  shape: 'hud-1',
})

const plan = atom({ plugin: 'kilo-hud', key: 'plan' } as const, [] as PlanLine[], {
  shape: 'plan-1',
})

const MARK = { done: '✓', now: '▶', next: '○' } as const
const COLOR = { done: 'success', now: 'claude', next: 'inactive' } as const

const section = (text: string, title: string): string[] =>
  (text.split(/^## /m).find(part => part.startsWith(title)) ?? '').split('\n').slice(1)

// The plan's goal, and of "What's next" its named lines and its steps.
function planOf(text: string): PlanLine[] {
  const plain = (words: string) => words.replace(/\s*\((?:`[^)]*`|known-gaps[^)]*)\)/g, '').replace(/[*`]/g, '').trim()
  const goal = section(text, 'The goal').find(line => line.trim() !== '') ?? ''
  const out: PlanLine[] = goal === '' ? [] : [{ kind: 'goal', name: 'Goal', text: plain(goal), isSub: false }]

  for (const line of section(text, "What's next")) {
    const step = /^(\s*)- \[([x> ])\] (.*)$/.exec(line)
    const named = /^- \*\*(.+?):\*\* (.*)$/.exec(line)

    if (step !== null) {
      const kind = step[2] === 'x' ? 'done' : step[2] === '>' ? 'now' : 'next'
      out.push({ kind, name: '', text: plain(step[3] ?? ''), isSub: step[1] !== '' })
    } else if (named !== null) {
      out.push({ kind: 'named', name: named[1] ?? '', text: plain(named[2] ?? ''), isSub: false })
    }
  }

  return out
}

type Found = { address: string; build: string | null }

const firstMatch = (text: string, pattern: RegExp): string => {
  const hit = pattern.exec(text)

  return hit === null ? '' : (hit[1] ?? '').trim()
}

const ago = (now: number, then: number): string => {
  if (then === 0) {
    return 'never'
  }

  const seconds = Math.max(0, Math.round((now - then) / 1000))

  if (seconds < 90) {
    return `${seconds} s ago`
  }

  return `${Math.round(seconds / 60)} min ago`
}

const isBehind = (state: Hud): boolean =>
  state.mindBuild !== '' && state.repoHead !== '' && state.mindBuild !== state.repoHead

const isUpdateReady = (state: Hud): boolean => state.isFound && isBehind(state)

const oneLine = (state: Hud): string => {
  if (!state.isFound) {
    const said = state.owner === 'unknown' ? '' : ` (you said: ${state.owner})`

    return `Kilo: not on the network${said}`
  }

  const battery = state.batteryMv > 0 ? ` · ${state.batteryMv} mV` : ''
  const update = isUpdateReady(state) ? ' · update ready' : ''

  return `Kilo: on at ${state.address}${battery}${update}`
}

let isBusy = false
let repo = ''

// The main checkout of the repository the session runs in, also from a worktree: the plan is kept there,
// and its virtualenv holds the kilo command.
async function findRepo($: EngineInterface): Promise<string> {
  if (repo === '') {
    try {
      const top = await $.process.run(['git', 'rev-parse', '--path-format=absolute', '--git-common-dir'], { timeoutMs: 5000 })

      if (top.exitCode === 0) {
        repo = top.stdout.trim().replace(/\/\.git$/, '')
      }
    } catch {
      repo = ''
    }
  }

  return repo
}

// The name lookup is a multicast question: it opens no connection to Kilo,
// so it does not wake him from light sleep. The full status does (it
// connects), so it is read only when he appears or when asked for.
async function poll($: EngineInterface, isStatusWanted: boolean): Promise<Hud> {
  if (isBusy) {
    return read($, hud)
  }

  isBusy = true

  try {
    const now: number = await $.clock.now()
    const before: Hud = await read($, hud)
    const REPO = await findRepo($)
    const KILO = `${REPO}/.venv/bin/kilo`
    let found: Found | null = null

    try {
      const looked = await $.process.run([KILO, 'find', '--json', '--timeout', '1.5'], {
        timeoutMs: 15000,
      })

      if (looked.exitCode === 0) {
        const list = JSON.parse(looked.stdout) as Found[]
        found = list.find(one => typeof one.address === 'string') ?? null
      }
    } catch {
      found = null
    }

    let repoHead = before.repoHead

    try {
      const head = await $.process.run(['git', '-C', REPO, 'rev-parse', '--short=8', 'HEAD'], {
        timeoutMs: 5000,
      })

      if (head.exitCode === 0) {
        repoHead = head.stdout.trim()
      }
    } catch {
      repoHead = before.repoHead
    }

    let next: Hud = {
      ...before,
      isFound: found !== null,
      address: found === null ? before.address : found.address,
      mindBuild: found === null ? before.mindBuild : (found.build ?? before.mindBuild),
      checkedAt: now,
      repoHead,
    }

    const isNew = found !== null && (!before.isFound || before.address !== found.address)

    if (found !== null && (isStatusWanted || isNew)) {
      try {
        const status = await $.process.run([KILO, '--host', found.address, 'status'], {
          timeoutMs: 20000,
        })

        if (status.exitCode === 0) {
          const text = status.stdout
          const battery = Number(firstMatch(text, /^battery\s+(\d+) mV/m))

          next = {
            ...next,
            mindBuild: firstMatch(text, /^mind\s+build (\w+)/m) || next.mindBuild,
            mode: firstMatch(text, /^mode\s+(\w+)/m),
            batteryMv: Number.isFinite(battery) ? battery : 0,
            firmware: firstMatch(text, /^firmware\s+(.*)$/m),
            statusAt: now,
            statusError: '',
          }
        } else {
          next = {
            ...next,
            statusError: (status.stderr || status.stdout).trim().split('\n').slice(-1)[0] ?? 'status failed',
          }
        }
      } catch {
        next = { ...next, statusError: 'status did not answer in time' }
      }
    }

    await update($, hud, () => next)
    $.ui.status(oneLine(next))

    if (before.checkedAt !== 0 && before.isFound !== next.isFound) {
      $.ui.toast(next.isFound ? `Kilo is on the network at ${next.address}` : 'Kilo left the network')
    }

    return next
  } finally {
    isBusy = false
  }
}

let planText = ''

async function readPlan($: EngineInterface): Promise<void> {
  try {
    const text = await $.fs.read(`${await findRepo($)}/${PLAN}`)

    if (text !== planText) {
      await update($, plan, () => planOf(text))
      planText = text
    }
  } catch {
    // (missing, or caught half written: the last one stays)
  }
}

let timers: Timer[] = []

function stopWatching(): void {
  timers.forEach(timer => timer.cancel())
  timers = []
}

// The plan and Kilo are looked at only while the panel is open.
async function openPanel($: EngineInterface): Promise<void> {
  stopWatching()
  timers = [
    $.clock.every(PLAN_MS, () => {
      void readPlan($)
    }),
    $.clock.every(POLL_MS, () => {
      void poll($, false)
    }),
  ]
  await readPlan($)
  await $.ui.open({ id: PANE, title: 'Kilo' })
  void poll($, false)
}

function summary(state: Hud, now: number): string {
  const lines = [oneLine(state)]

  if (state.isFound) {
    lines.push(
      `mind build ${state.mindBuild || '?'}, repository ${state.repoHead || '?'}: ${
        isUpdateReady(state) ? 'an update is ready to install' : 'up to date'
      }`,
    )

    if (state.statusAt !== 0) {
      lines.push(
        `mode ${state.mode || '?'}, battery ${state.batteryMv || '?'} mV, body firmware: ${
          state.firmware || '?'
        } (read ${ago(now, state.statusAt)})`,
      )
    }

    if (state.statusError !== '') {
      lines.push(`status: ${state.statusError}`)
    }
  }

  return lines.join('\n')
}

export const register: Register = on => {
  on('session.start', async ($, e, next) => {
    await $.command.register({
      name: 'hud',
      description: 'Open the side panel with the overall progress: the goal, the plan and how Kilo is; /hud close',
      argumentHint: '[close]',
    })
    await $.command.register({
      name: 'kilo',
      description: 'Read how Kilo is; /kilo up, /kilo down tell Claude whether he is powered and connected',
      argumentHint: '[up | down]',
    })

    return next(e)
  })

  on('ui.close', { id: PANE }, async ($, e, next) => {
    const closed = await next(e)
    stopWatching()

    return closed
  })

  on('command.run', { command: 'hud' }, async ($, e) => {
    const word = e.args.trim().toLowerCase()

    if (word === 'close') {
      await $.ui.close({ id: PANE })

      return { text: 'Panel closed.' }
    }

    if (word !== '') {
      return { text: 'Use /hud or /hud close.' }
    }

    await openPanel($)

    return { text: 'Panel open. /hud close closes it.' }
  })

  on('command.run', { command: 'kilo' }, async ($, e) => {
    const word = e.args.trim().toLowerCase()
    const now = await $.clock.now()

    if (word === 'up' || word === 'on') {
      await update($, hud, state => ({ ...state, owner: 'up' as const, ownerAt: now }))
      const state = await poll($, true)
      void $.prompt.submit({
        text: `/kilo up: Kilo is powered on with the network cable in.\n${summary(state, now)}`,
        asUser: true,
      })

      return { text: 'Told Claude that Kilo is powered on and connected.' }
    }

    if (word === 'down' || word === 'off') {
      await update($, hud, state => ({ ...state, owner: 'down' as const, ownerAt: now }))
      const state = await poll($, false)

      return {
        text: `Noted for Claude: Kilo is switched off or unplugged. Do not try to reach him until /kilo up.\n${oneLine(state)}`,
      }
    }

    if (word !== '') {
      return { text: 'Use /kilo, /kilo up or /kilo down.' }
    }

    const state = await poll($, true)

    return { text: summary(state, now) }
  })

  on('ui.render', { component: 'Pane', requestId: PANE }, async ($, e) => {
    const { Box, Progress, Text } = $.ui.resolve(e)
    const state = await read($, hud)
    const lines = await read($, plan)
    const now = await $.clock.now()
    const said = (name: string): string => lines.find(line => line.name === name)?.text ?? ''
    const steps = lines.filter(line => line.kind === 'done' || line.kind === 'now' || line.kind === 'next')
    const main = steps.filter(line => !line.isSub)
    const done = main.filter(line => line.kind === 'done').length
    const needed = said('Needed from you')
    const isAsked = needed !== '' && !/^nothing/i.test(needed)
    const isStale = isBehind(state)

    return (
      <Box flexDirection="column" gap={1}>
        <Box flexDirection="column">
          <Text bold color="suggestion">GOAL</Text>
          <Text>{said('Goal')}</Text>
        </Box>
        <Box flexDirection="column" borderStyle="round" borderColor="claude" paddingX={1}>
          <Text bold color="claude">WORKING ON NOW</Text>
          <Text>{said('Now')}</Text>
          <Text dimColor>{said('How it fits')}</Text>
        </Box>
        <Box flexDirection="column">
          <Text bold color="suggestion">PLAN</Text>
          {main.length > 0 && <Progress label="Big steps" value={done} max={main.length} valueText={`${done} of ${main.length} done`} color="success" />}
          {steps.map(line => {
            const kind = line.kind as keyof typeof MARK

            return (
              <Box paddingLeft={line.isSub ? 3 : 0} gap={1}>
                <Text bold={kind === 'now'} color={COLOR[kind]}>{MARK[kind]}</Text>
                <Text bold={kind === 'now'} dimColor={kind === 'done'}>{line.text}</Text>
              </Box>
            )
          })}
        </Box>
        <Box flexDirection="column" borderStyle="round" borderColor={isAsked ? 'warning' : 'inactive'} paddingX={1}>
          <Text bold color={isAsked ? 'warning' : 'success'}>FROM YOU</Text>
          <Text>{needed}</Text>
        </Box>
        <Box flexDirection="column">
          <Box gap={1}>
            <Text color={state.isFound ? 'success' : 'inactive'}>●</Text>
            <Text bold>{state.isFound ? 'Kilo is on the network' : 'Kilo is not on the network'}</Text>
          </Box>
          {state.isFound && <Text>{state.address}{state.mode === '' ? '' : ` · ${state.mode}`}{state.batteryMv > 0 ? ` · ${(state.batteryMv / 1000).toFixed(2)} V` : ''}</Text>}
          {state.isFound && state.mindBuild !== '' && (
            <Text color={isStale ? 'warning' : 'success'}>{isStale ? `his build ${state.mindBuild} is not the newest code, ${state.repoHead}` : 'his build is the newest code'}</Text>
          )}
          {state.statusError !== '' && <Text color="error">{state.statusError}</Text>}
          <Text dimColor>looked {ago(now, state.checkedAt)} · /kilo up · /kilo down · /hud close</Text>
        </Box>
      </Box>
    )
  })
}
