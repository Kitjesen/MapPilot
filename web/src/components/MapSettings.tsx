import { useMemo, useState, type ReactNode } from 'react'
import type { Bounds } from '../types/stairs.ts'
import { MapSettingsContext, type SettingsMap, type AgentMapPreview } from '../hooks/useMapSettings.ts'

export function MapSettingsProvider({ children }: { children: ReactNode }) {
  const [selection, setSelection] = useState<Bounds | null>(null)
  const [agentPreview, setAgentPreview] = useState<AgentMapPreview | null>(null)
  const [editing, setEditing] = useState(false)
  const [map, setMap] = useState<SettingsMap | null>(null)
  const value = useMemo(
    () => ({ selection, setSelection, agentPreview, setAgentPreview, editing, setEditing, map, setMap }),
    [selection, agentPreview, editing, map],
  )
  return <MapSettingsContext.Provider value={value}>{children}</MapSettingsContext.Provider>
}
