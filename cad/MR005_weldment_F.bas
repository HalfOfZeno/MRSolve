'==============================================================================
' MR005 - WELDMENT macro (rev F, 4 Nov 2026; = rev E for the MR005 export, FS 2027 only): turns the frame sketches of MR004_build_car_E.bas into structural members.
' Rev E = MR002_weldment.bas + tube SIZES: the build macro draws one sketch per optimised tube size, MR002_Tubes_S1 ..
' MR002_Tubes_S<N_SKU>, and this macro reads SKU<n>_OD / SKU<n>_WALL from the same MR004_variables.txt to pick the profile
'     <PROFILE_DIR>\Tube_<OD>x<WALL>.SLDLFP        e.g. Tube_31.75x1.24.SLDLFP  (mm, two decimals)
' A missing profile is listed in the final message with its OD and wall: make it once in the profile library (a 3D-sketch
' profile part with two concentric circles, OD and OD - 2 x wall) and re-run. Class sketches (_A / _B / _C / _D, a file
' without N_SKU) still use SizeA..SizeD.SLDLFP as in rev D.
' MATERIAL: FS 2027 T 3.2.2 - the primary structure is UNALLOYED carbon steel (1020 / 1026 DOM, EN 10305 E235 / E355).
'   Set the cut-list material to plain carbon steel, not 4130 (the profile folder name below is the team's library).
' HOW TO RUN: build the skeleton with MR004_build_car_E.bas (keep that part open), make a NEW EMPTY part the active window,
' run this macro (sub main). The sketches are copied (same coordinates), the Weldment feature is added and one Structural
' Member feature is made per tube size. Corner treatment is OFF; hoop arcs are merged into single bent bodies.
' UNTESTED: written without access to SolidWorks. Run on a COPY first.
'==============================================================================
Option Explicit

Const PROFILE_DIR As String = "C:\ProgramData\SOLIDWORKS\SOLIDWORKS 2025\weldment profiles\FSAE\Chromoloy\"
Const SKETCH_PREFIX As String = "MR002_Tubes_"
Const DEFAULT_VARS As String = "C:\Users\yoges\Documents\FSAE_SimSuite\reports\MR005\MR005_variables.txt"

Dim swApp As SldWorks.SldWorks
Dim swModel As SldWorks.ModelDoc2
Dim sm As SldWorks.SketchManager
Dim V As Object
Dim logTxt As String, missingProfiles As String
Dim nLines As Long, nArcs As Long, nSkipped As Long, nFallback As Long

Function LoadVars(path As String) As Boolean
    Dim ff As Integer, all As String, rows As Variant, i As Long, txt As String, p2 As Long, pe As Long
    Set V = CreateObject("Scripting.Dictionary")
    If path = "" Then Exit Function
    If Dir(path) = "" Then Exit Function
    ff = FreeFile
    Open path For Binary Access Read As #ff
    all = Space$(LOF(ff))
    Get #ff, , all
    Close #ff
    all = Replace(Replace(all, vbCrLf, vbLf), vbCr, vbLf)
    rows = Split(all, vbLf)
    For i = LBound(rows) To UBound(rows)
        txt = Trim$(rows(i))
        If Left$(txt, 1) = Chr$(34) Then
            p2 = InStr(2, txt, Chr$(34))
            pe = InStr(p2 + 1, txt, "=")
            If p2 > 1 And pe > 0 Then V(Mid$(txt, 2, p2 - 2)) = Val(Mid$(txt, pe + 1))
        End If
    Next i
    LoadVars = (V.Count > 0)
End Function

Function SkuDims(c As String, od As Double, wall As Double) As Boolean
    Dim n As String
    n = Mid$(c, 2)
    If V Is Nothing Then Exit Function
    If V.Exists("SKU" & n & "_OD") And V.Exists("SKU" & n & "_WALL") Then
        od = V("SKU" & n & "_OD"): wall = V("SKU" & n & "_WALL"): SkuDims = True
    End If
End Function

Function ProfilePath(c As String) As String
    Dim od As Double, wall As Double
    If Left$(c, 1) = "S" Then
        If SkuDims(c, od, wall) Then
            ProfilePath = PROFILE_DIR & "Tube_" & Format(od, "0.00") & "x" & Format(wall, "0.00") & ".SLDLFP"
        Else
            ProfilePath = PROFILE_DIR & "MR004_" & c & ".SLDLFP"
        End If
    Else
        ProfilePath = PROFILE_DIR & "Size" & c & ".SLDLFP"
    End If
End Function

Function SizeLabel(c As String) As String
    Dim od As Double, wall As Double
    Select Case c
        Case "A": SizeLabel = "25 x 2.5"
        Case "B": SizeLabel = "25.4 x 1.65"   ' FS T 3.2.1: 25.4 x 1.6 has I = 8508.8 < 8509 mm4 - the class-B profile must be 1.000 x 0.065
        Case "C": SizeLabel = "25.4 x 1.24"
        Case "D": SizeLabel = "35 x 1.2"
        Case Else
            If SkuDims(c, od, wall) Then SizeLabel = Format(od, "0.00") & " x " & Format(wall, "0.00") Else SizeLabel = c
    End Select
End Function

Function SketchCodes(d As Object) As Variant
    ' S1..S20 (MR004 sizes) first, then the rev D classes
    Dim codes() As String, n As Long, k As Long, c As Variant
    ReDim codes(0 To 24)
    For k = 1 To 20
        If Not d.FeatureByName(SKETCH_PREFIX & "S" & k) Is Nothing Then codes(n) = "S" & k: n = n + 1
    Next k
    For Each c In Array("A", "B", "C", "D")
        If Not d.FeatureByName(SKETCH_PREFIX & CStr(c)) Is Nothing Then codes(n) = CStr(c): n = n + 1
    Next c
    If n = 0 Then SketchCodes = Array(): Exit Function
    ReDim Preserve codes(0 To n - 1)
    SketchCodes = codes
End Function

Function FindRefPart() As Object
    Dim d As Object, path As String, e As Long, w As Long, cc As Variant
    Set d = swApp.GetFirstDocument
    Do While Not d Is Nothing
        If d.GetType = 1 Then
            cc = SketchCodes(d)
            If UBound(cc) >= LBound(cc) Then Set FindRefPart = d: Exit Function
        End If
        Set d = d.GetNext
    Loop
    path = InputBox("No open part contains MR002_Tubes_S1 / _A." & vbCrLf & "Full path of the chassis reference part (.SLDPRT):", "MR005 weldment", "")
    If path = "" Then Exit Function
    Set d = swApp.OpenDoc6(path, 1, 0, "", e, w)
    If d Is Nothing Then Exit Function
    Set FindRefPart = d
End Function

Sub BeginSketch(nm As String)
    Dim f As Object
    Set f = swModel.FeatureByName(nm)
    If Not f Is Nothing Then f.Name = nm & "_OLD" & Format(Now, "hhmm")
    swModel.ClearSelection2 True
    sm.Insert3DSketch True
    sm.AddToDB = True
End Sub

Sub EndSketch(nm As String)
    Dim f As Object
    sm.AddToDB = False
    sm.Insert3DSketch True
    Set f = swModel.FeatureByPositionReverse(0)
    If Not f Is Nothing Then f.Name = nm
End Sub

Function CopySketch(refDoc As Object, nm As String) As Long
    Dim f As Object, sk As Object, vv As Variant, i As Long, seg As Object, t As Long
    Dim p0 As Object, p1 As Object, pc As Object, r As Double
    Dim mx As Double, my As Double, mz As Double, ml As Double, made As Long, s As Object
    Set f = refDoc.FeatureByName(nm)
    If f Is Nothing Then Exit Function
    Set sk = f.GetSpecificFeature2
    vv = sk.GetSketchSegments
    If IsEmpty(vv) Then Exit Function
    BeginSketch nm
    For i = LBound(vv) To UBound(vv)
        Set seg = vv(i)
        t = seg.GetType
        If t = 0 Then
            Set p0 = seg.GetStartPoint2: Set p1 = seg.GetEndPoint2
            Set s = sm.CreateLine(p0.X, p0.Y, p0.Z, p1.X, p1.Y, p1.Z)
            If s Is Nothing Then nSkipped = nSkipped + 1 Else made = made + 1: nLines = nLines + 1
        ElseIf t = 1 Then
            Set p0 = seg.GetStartPoint2: Set p1 = seg.GetEndPoint2: Set pc = seg.GetCenterPoint2
            r = seg.GetRadius
            mx = (p0.X - pc.X) + (p1.X - pc.X): my = (p0.Y - pc.Y) + (p1.Y - pc.Y): mz = (p0.Z - pc.Z) + (p1.Z - pc.Z)
            ml = Sqr(mx * mx + my * my + mz * mz)
            If ml < 0.0000001 Then
                nSkipped = nSkipped + 1
            Else
                mx = pc.X + r * mx / ml: my = pc.Y + r * my / ml: mz = pc.Z + r * mz / ml
                Set s = Nothing
                On Error Resume Next
                Set s = sm.Create3PointArc(p0.X, p0.Y, p0.Z, p1.X, p1.Y, p1.Z, mx, my, mz)
                On Error GoTo 0
                If Not s Is Nothing Then
                    made = made + 1: nArcs = nArcs + 1
                Else
                    Set s = sm.CreateLine(p0.X, p0.Y, p0.Z, mx, my, mz): Set s = sm.CreateLine(mx, my, mz, p1.X, p1.Y, p1.Z)
                    made = made + 1: nLines = nLines + 2: nFallback = nFallback + 1
                End If
            End If
        Else
            nSkipped = nSkipped + 1
        End If
    Next i
    EndSketch nm
    CopySketch = made
End Function

Function ProfileConfigs(path As String) As Variant
    Dim d As Object, e As Long, w As Long, vv As Variant
    ProfileConfigs = Array()
    On Error Resume Next
    Set d = swApp.OpenDoc6(path, 1, 1, "", e, w)
    If Not d Is Nothing Then
        vv = d.GetConfigurationNames
        If Not IsEmpty(vv) Then ProfileConfigs = vv
        swApp.CloseDoc d.GetTitle
    End If
    On Error GoTo 0
End Function

Function TryInsert(path As String, vSegs As Variant, cfg As String) As Object
    Dim fm As Object, grp As Object, groups(0) As Object
    Set fm = swModel.FeatureManager
    swModel.ClearSelection2 True
    Set grp = fm.CreateStructuralMemberGroup
    grp.Segments = vSegs
    grp.ApplyCornerTreatment = False
    Set groups(0) = grp
    On Error Resume Next
    Set TryInsert = fm.InsertStructuralWeldment5(path, 0, False, groups, cfg)
    On Error GoTo 0
End Function

Function MakeMembers(c As String) As Boolean
    Dim nm As String, f As Object, sk As Object, vSegs As Variant
    Dim feat As Object, path As String, cfg As String, fd As Object, ok As Boolean, cfgs As Variant, i As Long, tried As String
    Dim od As Double, wall As Double
    nm = SKETCH_PREFIX & c
    Set f = swModel.FeatureByName(nm)
    If f Is Nothing Then Exit Function
    Set sk = f.GetSpecificFeature2
    vSegs = sk.GetSketchSegments
    If IsEmpty(vSegs) Then Exit Function
    path = ProfilePath(c)
    If Dir(path) = "" Then
        If SkuDims(c, od, wall) Then
            missingProfiles = missingProfiles & "  " & Mid$(path, Len(PROFILE_DIR) + 1) & "  (OD " & Format(od, "0.00") & ", ID " & Format(od - 2 * wall, "0.00") & ")" & vbCrLf
        Else
            missingProfiles = missingProfiles & "  " & path & vbCrLf
        End If
        Exit Function
    End If
    cfg = ""
    Set feat = TryInsert(path, vSegs, cfg)
    If feat Is Nothing Then
        cfgs = ProfileConfigs(path)
        If UBound(cfgs) >= LBound(cfgs) Then
            For i = LBound(cfgs) To UBound(cfgs)
                cfg = CStr(cfgs(i)): tried = tried & "'" & cfg & "' "
                Set feat = TryInsert(path, vSegs, cfg)
                If Not feat Is Nothing Then Exit For
            Next i
        End If
    End If
    If feat Is Nothing Then
        logTxt = logTxt & "FAILED: " & nm & " -> " & path & "  (tried '' " & tried & ")" & vbCrLf
        Exit Function
    End If
    feat.Name = "Tubes " & c & " (" & SizeLabel(c) & ")"
    ok = False
    On Error Resume Next
    Set fd = feat.GetDefinition
    ok = fd.AccessSelections(swModel, Nothing)
    fd.MergeArcSegmentBodies = True
    ok = feat.ModifyDefinition(fd, swModel, Nothing)
    If Not ok Then fd.ReleaseSelectionAccess
    On Error GoTo 0
    logTxt = logTxt & c & " (" & SizeLabel(c) & "): " & (UBound(vSegs) - LBound(vSegs) + 1) & " segments, arcs merged: " & ok & vbCrLf
    MakeMembers = True
End Function

Sub main()
    Set swApp = Application.SldWorks
    Set swModel = swApp.ActiveDoc
    If swModel Is Nothing Then MsgBox "Make the new (empty) weldment part the active window first.": Exit Sub
    If swModel.GetType <> 1 Then MsgBox "The active document is not a part.": Exit Sub
    Set sm = swModel.SketchManager
    If Not sm.ActiveSketch Is Nothing Then MsgBox "Close the open sketch first.": Exit Sub
    If Dir(PROFILE_DIR, vbDirectory) = "" Then MsgBox "Profile folder not found:" & vbCrLf & PROFILE_DIR: Exit Sub
    Dim vp As String
    vp = InputBox("MR004_variables.txt (tube sizes SKU<n>_OD / _WALL); leave empty for class sketches only", "MR005 weldment", DEFAULT_VARS)
    LoadVars vp

    Dim c As Variant, refDoc As Object, sameDoc As Boolean, nFeat As Long, codes As Variant
    codes = SketchCodes(swModel)
    If UBound(codes) >= LBound(codes) Then
        sameDoc = True: Set refDoc = swModel
    Else
        Set refDoc = FindRefPart()
        If refDoc Is Nothing Then MsgBox "Reference part with MR002_Tubes_S1 / _A not found.": Exit Sub
        If refDoc.GetPathName = swModel.GetPathName Then MsgBox "Reference and weldment are the same file.": Exit Sub
        codes = SketchCodes(refDoc)
        Set swModel = swApp.ActivateDoc3(swModel.GetTitle, False, 0, 0)
        Set sm = swModel.SketchManager
    End If
    nLines = 0: nArcs = 0: nSkipped = 0: logTxt = "": missingProfiles = ""
    If Not sameDoc Then
        For Each c In codes
            CopySketch refDoc, SKETCH_PREFIX & CStr(c)
        Next c
        swModel.ForceRebuild3 False
        logTxt = logTxt & "Copied " & nLines & " lines + " & nArcs & " arcs (" & nFallback & " arcs as 2 lines, skipped " & nSkipped & ")" & vbCrLf
    End If
    Dim swPart As SldWorks.PartDoc
    Set swPart = swModel
    If Not swPart.IsWeldment Then swModel.FeatureManager.InsertWeldmentFeature
    For Each c In codes
        If MakeMembers(CStr(c)) Then nFeat = nFeat + 1
    Next c
    swModel.ForceRebuild3 True
    swModel.ViewZoomtofit2
    If missingProfiles <> "" Then logTxt = logTxt & vbCrLf & "MAKE THESE PROFILES (then re-run):" & vbCrLf & missingProfiles
    MsgBox "MR005 weldment: " & nFeat & " structural-member feature(s)." & vbCrLf & logTxt & vbCrLf & _
           "Material: plain carbon steel (FS T 3.2.2). Next: Trim/Extend, then the cut list.", IIf(nFeat > 0, vbInformation, vbExclamation)
End Sub
