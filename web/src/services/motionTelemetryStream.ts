import type { GlobalPathEvent, LocalPathEvent, OdometryEvent } from '../types'

export interface MotionTelemetrySnapshot {
  connected: boolean
  odometry: OdometryEvent | null
  odometrySeq: number
  odometryReceivedAtMs: number
  globalPath: GlobalPathEvent | null
  globalPathSeq: number
  localPath: LocalPathEvent | null
  localPathSeq: number
}

export const EMPTY_MOTION_TELEMETRY: MotionTelemetrySnapshot = {
  connected: false,
  odometry: null,
  odometrySeq: 0,
  odometryReceivedAtMs: 0,
  globalPath: null,
  globalPathSeq: 0,
  localPath: null,
  localPathSeq: 0,
}

/** High-rate pose and path stream kept outside application-wide React state. */
export function createMotionTelemetryStream() {
  let snapshot: MotionTelemetrySnapshot = EMPTY_MOTION_TELEMETRY
  const listeners = new Set<() => void>()

  const publish = (next: MotionTelemetrySnapshot) => {
    snapshot = next
    listeners.forEach(listener => listener())
  }

  return {
    getSnapshot: () => snapshot,
    subscribe(listener: () => void) {
      listeners.add(listener)
      return () => { listeners.delete(listener) }
    },
    setConnected(connected: boolean) {
      if (connected !== snapshot.connected) {
        publish({ ...snapshot, connected })
      }
    },
    ingestOdometry(odometry: OdometryEvent | null, receivedAtMs: number) {
      publish({
        ...snapshot,
        odometry,
        odometrySeq: snapshot.odometrySeq + 1,
        odometryReceivedAtMs: receivedAtMs,
      })
    },
    ingestGlobalPath(globalPath: GlobalPathEvent | null) {
      publish({
        ...snapshot,
        globalPath,
        globalPathSeq: snapshot.globalPathSeq + 1,
      })
    },
    ingestLocalPath(localPath: LocalPathEvent | null) {
      publish({
        ...snapshot,
        localPath,
        localPathSeq: snapshot.localPathSeq + 1,
      })
    },
  }
}

export type MotionTelemetryStream = ReturnType<typeof createMotionTelemetryStream>
