import { useEffect, useState, useSyncExternalStore } from 'react'
import { fetchNavigationTaskStatus } from '../services/api'
import {
  currentNavigationTaskStore,
  type CurrentNavigationTaskIdentity,
} from '../services/currentNavigationTask'
import type { NavigationTaskStatusQueryResponse } from '../types'

export const CURRENT_NAVIGATION_TASK_POLL_INTERVAL_MS = 2_000
export const UNKNOWN_TASK_MAX_POLLS = 3
export const UNKNOWN_TASK_GRACE_S = 15
export const STALE_DISMISS_POLLS = 3

export type NavigationTaskQuerySnapshot = NavigationTaskStatusQueryResponse

interface PollingState {
  identityKey: string | null
  snapshot: NavigationTaskQuerySnapshot | null
  loading: boolean
  stale: boolean
  error: string | null
  unknownConfirmed: boolean
  staleConfirmed: boolean
}

export interface CurrentNavigationTaskState {
  identity: CurrentNavigationTaskIdentity | null
  snapshot: NavigationTaskQuerySnapshot | null
  loading: boolean
  stale: boolean
  error: string | null
  unknownConfirmed: boolean
  staleConfirmed: boolean
  dismiss: () => void
}

function taskIdentityKey(identity: CurrentNavigationTaskIdentity | null): string | null {
  if (!identity) return null
  return `${identity.task_id}\u0000${identity.request_id}\u0000${identity.submitted_at}`
}

function errorMessage(error: unknown): string {
  return error instanceof Error ? error.message : String(error)
}

function isTerminal(snapshot: NavigationTaskQuerySnapshot): boolean {
  if (!snapshot.found || !snapshot.status) return false
  if (snapshot.status.terminal === true) return true

  const stateName = String(snapshot.status.state_name ?? '').toUpperCase()
  return ['FAILED', 'REACHED', 'CANCELLED', 'SUCCESS'].includes(stateName)
}

export function useCurrentNavigationTask(): CurrentNavigationTaskState {
  const identity = useSyncExternalStore(
    currentNavigationTaskStore.subscribe,
    currentNavigationTaskStore.getSnapshot,
    currentNavigationTaskStore.getSnapshot,
  )
  const identityKey = taskIdentityKey(identity)
  const [polling, setPolling] = useState<PollingState>({
    identityKey: null,
    snapshot: null,
    loading: false,
    stale: false,
    error: null,
    unknownConfirmed: false,
    staleConfirmed: false,
  })

  useEffect(() => {
    let cancelled = false
    let timer: number | undefined
    let unknownPolls = 0
    let stalePolls = 0

    if (!identity || !identityKey) {
      setPolling({
        identityKey: null,
        snapshot: null,
        loading: false,
        stale: false,
        error: null,
        unknownConfirmed: false,
        staleConfirmed: false,
      })
      return undefined
    }

    setPolling({
      identityKey,
      snapshot: null,
      loading: true,
      stale: false,
      error: null,
      unknownConfirmed: false,
      staleConfirmed: false,
    })

    const scheduleNext = (load: () => Promise<void>) => {
      timer = window.setTimeout(() => void load(), CURRENT_NAVIGATION_TASK_POLL_INTERVAL_MS)
    }

    const load = async (): Promise<void> => {
      try {
        const next = await fetchNavigationTaskStatus(identity.task_id)
        if (cancelled) return

        stalePolls = 0
        if (!next.found) {
          unknownPolls += 1
          const ageS = Date.now() / 1000 - identity.submitted_at
          const confirmedUnknown = unknownPolls >= UNKNOWN_TASK_MAX_POLLS
            || (Number.isFinite(ageS) && ageS >= UNKNOWN_TASK_GRACE_S)
          setPolling({
            identityKey,
            snapshot: next,
            loading: false,
            stale: false,
            error: null,
            unknownConfirmed: confirmedUnknown,
            staleConfirmed: false,
          })
          if (!confirmedUnknown) scheduleNext(load)
          return
        }

        unknownPolls = 0
        setPolling({
          identityKey,
          snapshot: next,
          loading: false,
          stale: false,
          error: null,
          unknownConfirmed: false,
          staleConfirmed: false,
        })
        if (!isTerminal(next)) scheduleNext(load)
      } catch (error: unknown) {
        if (cancelled) return

        stalePolls += 1
        const confirmedStale = stalePolls >= STALE_DISMISS_POLLS
        setPolling(previous => previous.identityKey === identityKey
          ? {
              ...previous,
              loading: false,
              stale: true,
              error: errorMessage(error),
              staleConfirmed: confirmedStale,
            }
          : {
              identityKey,
              snapshot: null,
              loading: false,
              stale: true,
              error: errorMessage(error),
              unknownConfirmed: false,
              staleConfirmed: confirmedStale,
            })
        scheduleNext(load)
      }
    }

    void load()
    return () => {
      cancelled = true
      if (timer !== undefined) window.clearTimeout(timer)
    }
  }, [identity, identityKey])

  const isCurrent = identityKey !== null && polling.identityKey === identityKey
  return {
    identity,
    snapshot: isCurrent ? polling.snapshot : null,
    loading: isCurrent ? polling.loading : identity !== null,
    stale: isCurrent ? polling.stale : false,
    error: isCurrent ? polling.error : null,
    unknownConfirmed: isCurrent ? polling.unknownConfirmed : false,
    staleConfirmed: isCurrent ? polling.staleConfirmed : false,
    dismiss: currentNavigationTaskStore.clear,
  }
}
