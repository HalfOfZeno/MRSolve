'==============================================================================
' MR003 front-bay add-on for MR002_build_car_D.bas (4 Nov 2026, SimSuite v3 export)
'
' 1. ROCKER ON THE UPPER FBHS. In MR002_build_car_D.bas, Draw_Tubes, block "front rocker / damper laterals", replace
'        A2 = Lerp(BB, F1, (rkx - bx) / (fx - bx))        ' rocker lateral on the lower support
'    with
'        If GetOpt("OPT_FRONT_ROCKER_UP", 0) <> 0 Then
'            A2 = Lerp(BT, FUp, (rkx - bx) / (fx - bx))   ' v3: rocker lateral on the UPPER support (pivot hangs under it)
'        Else
'            A2 = Lerp(BB, F1, (rkx - bx) / (fx - bx))    ' MR002E: rocker lateral on the lower support
'        End If
'    The v3 variable file sets OPT_FRONT_ROCKER_UP = 1. Older files do not have it, so they build exactly as before.
'
' 2. PACKAGING ENVELOPES. Paste the two subs below into the same module, and add the line
'        Sketch_Packaging
'    in Sub main() after "Sketch_Driver". The sketch MR003_Packaging draws the pedal-box envelope (PEDAL_*) and
'    every ENV_<NAME>_X0/X1/Y0/Y1/Z0/Z1 box in the variable file as wire boxes. They are keep-outs: nothing structural
'    may enter them. The pedal box itself is the real part (240 W x 330 D x 230 H). Place your placeholder STEP inside
'    the PEDAL box with the pedal pads at DRV_TOE_X.
' UNTESTED: written without access to SolidWorks. Run on a COPY first.
'==============================================================================

Sub WireBox(ByVal x0 As Double, ByVal x1 As Double, ByVal y0 As Double, ByVal y1 As Double, ByVal z0 As Double, ByVal z1 As Double)
    Ln P3(x0, y0, z0), P3(x1, y0, z0): Ln P3(x0, y1, z0), P3(x1, y1, z0)
    Ln P3(x0, y0, z1), P3(x1, y0, z1): Ln P3(x0, y1, z1), P3(x1, y1, z1)
    Ln P3(x0, y0, z0), P3(x0, y1, z0): Ln P3(x1, y0, z0), P3(x1, y1, z0)
    Ln P3(x0, y0, z1), P3(x0, y1, z1): Ln P3(x1, y0, z1), P3(x1, y1, z1)
    Ln P3(x0, y0, z0), P3(x0, y0, z1): Ln P3(x0, y1, z0), P3(x0, y1, z1)
    Ln P3(x1, y0, z0), P3(x1, y0, z1): Ln P3(x1, y1, z0), P3(x1, y1, z1)
End Sub

Sub Sketch_Packaging()
    Dim k As Variant, nm As String, n As Long
    BeginSketch "MR003_Packaging"
    If V.Exists("PEDAL_X0") Then
        WireBox G("PEDAL_X0"), G("PEDAL_X1"), -G("PEDAL_Y"), G("PEDAL_Y"), G("PEDAL_Z0"), G("PEDAL_Z1")
        n = n + 1
    End If
    For Each k In V.Keys
        nm = CStr(k)
        If Left$(nm, 4) = "ENV_" And Right$(nm, 3) = "_X0" Then
            nm = Left$(nm, Len(nm) - 3)
            WireBox G(nm & "_X0"), G(nm & "_X1"), G(nm & "_Y0"), G(nm & "_Y1"), G(nm & "_Z0"), G(nm & "_Z1")
            n = n + 1
        End If
    Next k
    EndSketch
    logTxt = logTxt & "MR003_Packaging: " & n & " envelope boxes" & vbCrLf
End Sub
