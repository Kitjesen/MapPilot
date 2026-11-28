import { createContext, useContext } from 'react'
import type { Bounds } from '../types/stairs.ts'
import type { MapEditScene } from '../types/mapEdit.ts'

export interface SettingsMap {
  name: string
  contentEpoch: number
  active: boolean
  readOnly: boolean
  onChanged(): void
}

export interface AgentMapPreview {
  mapId: string
  contentEpoch: number
  scene: MapEditScene
}

export const MapSettingsContext = createContext<{
  selection: Bounds | null
  setSelection(value: Bounds | null): void
  agentPreview: AgentMapPreview | null
  setAgentPreview(value: AgentMapPreview | null): void
  editing: boolean
  setEditing(value: boolean): void
  map: SettingsMap | null
  setMap(value: SettingsMap | null): void
} | null>(null)

export function useMapSettings() { return useContext(MapSettingsContext) }
